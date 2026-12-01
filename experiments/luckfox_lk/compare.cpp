/** @file compare.cpp
 * @brief Проверка примера Luckfox LK на RV1106. stdin — кадры Y8 1920×1072,
 * stdout — координаты в исходных пикселях и время аппаратных вызовов.
 */
#include "rve_lk.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_ive.h"
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

constexpr int W = 1920, H = 1072, N = 200; ///< Общее рабочее окно и предел точек примера.
using Clock = std::chrono::steady_clock;

/** @brief Проверяет код SDK. @param rc Код возврата. @param op Имя операции. */
static void check(int rc, const char *op)
{
    if (rc) {
        fprintf(stderr, "%s: 0x%x\n", op, rc);
        throw std::runtime_error(op);
    }
}

/** @brief Дожидается завершения операции перед использованием результата. */
static void wait_ive(IVE_HANDLE h)
{
    bool done = false;
    for (int i = 0; i < 1000 && !done; ++i)
        check(RK_MPI_IVE_Query(h, &done, true), "Query");
    if (!done) throw std::runtime_error("unfinished IVE operation");
}

/** @brief Владеет блоком CMA до завершения сравнения. */
struct Buffer {
    MB_BLK block = nullptr;
    IVE_MEM_INFO_S mem{};
    Buffer() = default;
    Buffer(const Buffer &) = delete;
    ~Buffer() { if (block) RK_MPI_MMZ_Free(block); }
    /** @brief Резервирует физически непрерывную память. @param bytes Ёмкость в байтах. */
    void alloc(unsigned bytes) {
        check(RK_MPI_MMZ_Alloc(&block, bytes, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE), "alloc");
        mem.u32Size = bytes;
        mem.u64VirAddr = (uintptr_t)RK_MPI_MB_Handle2VirAddr(block);
        mem.u64PhyAddr = RK_MPI_MB_Handle2PhysAddr(block);
    }
    /** @brief Возвращает адрес для CPU на время жизни блока. */
    template<class T> T *data() { return (T *)(uintptr_t)mem.u64VirAddr; }
    /** @brief Синхронизирует представления CPU и ускорителя. @param mode Тип доступа CPU. */
    void sync(int mode) {
        check(RK_MPI_MMZ_FlushCacheStart(block, 0, mem.u32Size, mode), "cache start");
        check(RK_MPI_MMZ_FlushCacheEnd(block, 0, mem.u32Size, mode), "cache end");
    }
};

/** @brief Описывает изображение Y8 в чужом CMA-буфере. */
static IVE_IMAGE_S image(Buffer &b, int w, int h)
{
    IVE_IMAGE_S im{};
    im.enType = IVE_IMAGE_TYPE_U8C1;
    im.u32Width = w; im.u32Height = h; im.au32Stride[0] = (w + 15) & ~15;
    im.au64VirAddr[0] = b.mem.u64VirAddr; im.au64PhyAddr[0] = b.mem.u64PhyAddr;
    return im;
}

/** @brief Пирамида Luckfox, фильтр 5×5 и децимация DMA на каждом уровне. */
struct Pyramid {
    Buffer levels[4];
    IVE_IMAGE_S im[4];
    Pyramid() {
        for (int i = 0; i < 4; ++i) {
            int w = W >> i, h = H >> i;
            levels[i].alloc(((w + 15) & ~15) * h);
            im[i] = image(levels[i], w, h);
        }
    }
    /** @brief Строит уровни 1…3 после записи исходного кадра в уровень 0. */
    void build(Buffer &tmp) {
        IVE_FILTER_CTRL_S filter{};
        filter.u8Norm = 8;
        const int binomial[] = {1,4,6,4,1};
        for (int i = 0; i < 25; ++i) filter.as8Mask[i] = binomial[i/5] * binomial[i%5];
        IVE_DMA_CTRL_S dma{};
        dma.enMode = IVE_DMA_MODE_INTERVAL_COPY;
        dma.u8HorSegSize = 2; dma.u8ElemSize = 1; dma.u8VerSegRows = 2;
        for (int i = 0; i < 3; ++i) {
            auto filtered = image(tmp, im[i].u32Width, im[i].u32Height);
            IVE_HANDLE h;
            check(RK_MPI_IVE_Filter(&h,&im[i],&filtered,&filter,true),"Filter");
            wait_ive(h);
            IVE_DATA_S a{}, b{};
            check(RK_MPI_IVE_CvtImageToData(&filtered,&a),"filter descriptor");
            check(RK_MPI_IVE_CvtImageToData(&im[i+1],&b),"DMA descriptor");
            check(RK_MPI_IVE_DMA(&h,&a,&b,&dma,true),"DMA");
            wait_ive(h);
        }
    }
};

/** @brief Два этапа детектора Shi–Tomasi с параметрами образца SDK. */
struct Corners {
    Buffer candidates, work, result;
    Corners() {
        candidates.alloc(W*H*2+sizeof(IVE_ST_CANDI_STACK_SIZE_S));
        work.alloc(W*H+2*sizeof(IVE_ST_CORNER_MEM_S));
        result.alloc(sizeof(IVE_ST_CORNER_INFO_S));
    }
    /** @brief Возвращает точки в общем поле обоих трекеров. */
    std::vector<cv::Point2f> detect(IVE_IMAGE_S &im, int margin) {
        IVE_HANDLE h;
        IVE_ST_CANDI_CORNER_CTRL_S cand{};
        cand.u0q8QualityLevel = 25;
        IVE_ST_CORNER_CTRL_S ctrl{};
        ctrl.stMem = work.mem; ctrl.u16MaxCornerNum = N; ctrl.u16MinDist = 10;
        check(RK_MPI_IVE_STCandiCorner(&h,&im,&candidates.mem,&cand,true),"STCandiCorner");
        wait_ive(h);
        check(RK_MPI_IVE_STCorner(&h,&im,&candidates.mem,&result.mem,&ctrl,true),"STCorner");
        wait_ive(h);
        result.sync(RK_MMZ_SYNC_READONLY);
        auto *out = result.data<IVE_ST_CORNER_INFO_S>();
        if (out->u16CornerNum > N) throw std::runtime_error("bad corner count");
        std::vector<cv::Point2f> points;
        for (unsigned i = 0; i < out->u16CornerNum; ++i) {
            auto p = out->astCorner[i];
            if (p.u16X >= margin && p.u16Y >= margin && p.u16X < W-margin && p.u16Y < H-margin)
                points.emplace_back(p.u16X, p.u16Y);
        }
        return points;
    }
};

/** @brief Вычисляет субпиксельный LK по подготовленным четырём уровням. */
struct ExternalLK {
    Buffer input, output, status, error;
    ExternalLK() {
        input.alloc(500*sizeof(IVE_POINT_S25Q7_S)); output.alloc(input.mem.u32Size);
        status.alloc(512); error.alloc(1024);
    }
    /** @brief Выполняет LK без подсказки и возвращает исходные байты статуса. */
    void run(Pyramid &a, Pyramid &b, const std::vector<cv::Point2f> &p,
             std::vector<cv::Point2f> &q, std::vector<unsigned char> &s, int eig) {
        IVE_LK_OPTICAL_FLOW_PYR_CTRL_S ctrl{};
        ctrl.enOutMode = IVE_LK_OPTICAL_FLOW_PYR_OUT_MODE_BOTH;
        ctrl.u8MaxLevel = 3; ctrl.u8IterCnt = 20; ctrl.u0q11Eps = 32;
        ctrl.u0q8MinEigThr = eig; ctrl.u16PtsNum = p.size();
        auto *src = input.data<IVE_POINT_S25Q7_S>();
        for (size_t i=0; i<p.size(); ++i) {
            src[i].s25q7X = cvRound(128*p[i].x); src[i].s25q7Y = cvRound(128*p[i].y);
        }
        input.sync(RK_MMZ_SYNC_RW);
        memset(output.data<char>(),0xAB,output.mem.u32Size); output.sync(RK_MMZ_SYNC_RW);
        memset(status.data<char>(),0xEE,status.mem.u32Size); status.sync(RK_MMZ_SYNC_RW);
        IVE_HANDLE h;
        check(RK_MPI_IVE_LKOpticalFlowPyr(&h,a.im,b.im,&input.mem,&output.mem,&status.mem,
                                          &error.mem,&ctrl,true),"LKOpticalFlowPyr");
        wait_ive(h);
        output.sync(RK_MMZ_SYNC_READONLY); status.sync(RK_MMZ_SYNC_READONLY);
        auto *dst = output.data<IVE_POINT_S25Q7_S>();
        q.resize(p.size()); s.assign(status.data<unsigned char>(),status.data<unsigned char>()+p.size());
        for (size_t i=0; i<p.size(); ++i) q[i] = cv::Point2f(dst[i].s25q7X/128.f,dst[i].s25q7Y/128.f);
    }
};

/** @brief Возвращает прошедшее время в миллисекундах. */
static double elapsed(Clock::time_point start)
{
    return std::chrono::duration<double,std::milli>(Clock::now()-start).count();
}

/** @brief Читает точное число кадров, сравнивает соседние пары по одним исходным точкам. */
static void compare(RveLk *lk, int count, int eig, const char *mode)
{
    Pyramid pyr[2]; Buffer tmp; tmp.alloc(W*H);
    ExternalLK ext; Corners corners;
    bool synthetic = strcmp(mode,"pairs")==0;
    bool follow = strcmp(mode,"follow")==0;
    std::vector<cv::Point2f> surviving;
    for (int f=0; f<count; ++f) {
        int cur=f%2, prev=1-cur;
        cv::Mat img = rve_lk_slot_mat(lk,cur);
        if (fread(img.data,1,W*H,stdin) != W*H) throw std::runtime_error("short frame");
        rve_lk_slot_written(lk,cur);
        memcpy(pyr[cur].levels[0].data<char>(), img.data,W*H);
        pyr[cur].levels[0].sync(RK_MMZ_SYNC_RW);
        auto start=Clock::now();
        pyr[cur].build(tmp);
        double build_ms=elapsed(start);
        if ((!f && !follow) || (synthetic && !(f%2))) continue;
        if (!f) prev = cur; // В образце первая пара состоит из того же самого кадра.
        start=Clock::now();
        auto p = follow && f>0 ? surviving : corners.detect(pyr[prev].im[0], follow ? 0 : 16);
        double detect_ms=elapsed(start);
        std::vector<cv::Point2f> q0,q1;
        std::vector<unsigned char> s0,s1;
        double ms[2]{};
        if (!p.empty()) for (int k=0; k<2; ++k) {
            int variant=(k+(synthetic ? f/2 : f))%2;
            start=Clock::now();
            if (variant) ext.run(pyr[prev],pyr[cur],p,q1,s1,eig);
            else check(rve_lk_track(lk,prev,cur,p,cv::Point(),q0,s0),"current KLT");
            ms[variant]=elapsed(start);
        }
        printf("pair,%d,%u,%.3f,%.3f,%.3f,%.3f\n",f,(unsigned)p.size(),detect_ms,build_ms,ms[0],ms[1]);
        for (size_t i=0; i<p.size(); ++i)
            printf("pt,%d,%.0f,%.0f,%u,%.3f,%.3f,%u,%.3f,%.3f\n",f,p[i].x,p[i].y,
                   s0[i],q0[i].x,q0[i].y,s1[i],q1[i].x,q1[i].y);
        if (follow) {
            surviving.clear();
            for (size_t i=0; i<p.size(); ++i) {
                if (s1[i]==1 && q1[i].x>=0 && q1[i].x<W && q1[i].y>=0 && q1[i].y<H)
                    surviving.push_back(q1[i]);
            }
            if (surviving.empty()) {
                printf("exhausted,%d\n",f);
                return;
            }
        }
        fflush(stdout);
    }
}

/** @brief Принимает число кадров, общий порог LK и режим pairs, video или follow. */
int main(int argc,char **argv)
{
    if (argc!=4 || atoi(argv[1])<2 || (strcmp(argv[3],"pairs") && strcmp(argv[3],"video") && strcmp(argv[3],"follow"))) return 2;
    if (RK_MPI_SYS_Init()) return 3;
    int eig=atoi(argv[2]);
    rve_lk_set_min_eig(eig);
    RveLk *lk=rve_lk_open(W,H,false);
    int code=0;
    if (!lk) code=4;
    else {
        try { compare(lk,atoi(argv[1]),eig,argv[3]); }
        catch (const std::exception &e) { fprintf(stderr,"%s\n",e.what()); code=5; }
        rve_lk_close(lk);
    }
    RK_MPI_SYS_Exit();
    return code;
}
