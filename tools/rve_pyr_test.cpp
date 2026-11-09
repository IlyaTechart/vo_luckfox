/**
 * @file rve_pyr_test.cpp
 * @brief Опыт с RVE: пирамида (RK_MPI_IVE_Pyramid_Create) и KLT по готовым пирамидам
 *        (RK_MPI_IVE_LKOpticalFlowPyr) с подсказкой (bUseInitFlow).
 *
 * Документации и примеров у Rockchip нет, поэтому форматы проверяются опытом:
 * синтетическая текстура 1920×1080 и её копия, сдвинутая на известную величину, —
 * правильный ответ заранее известен.
 *
 * Итог опыта (02.11.2026):
 *  - Pyramid_Create (~11 мс на кадр) строит всю пирамиду, включая копию уровня 0, в своей рабочей
 *    памяти stPyramidMem (у каждого кадра — своя) и сам подставляет адреса уровней;
 *  - LKOpticalFlowPyr (~1–5 мс) даёт непредсказуемый результат: точки то не меняются, то мусор,
 *    статус пишется через раз, ошибка — никогда. Не используем;
 *  - обычный LKOpticalFlow на «окнах» (адрес начала сдвинут на подсказку) работает точно
 *    (ошибка ~0,1 px при сдвиге 63 px и ошибке подсказки до 8 px), если ширина и высота окна
 *    кратны 16 И (ширина/8)·(высота/8) кратно 16 (опыт «grid»: ширина 1904/1888/1872 при высоте
 *    1072 — мусор, кратная 64 — всегда верно; WAL=64/32 задаёт кратность ширины). Адрес начала
 *    может быть любым. Без подсказки сдвиг 63 px не находится.
 *
 * Запуск на плате: ./rve_pyr_test
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_ive.h"

#define W 1920      ///< ширина кадра
#define H 1080      ///< высота кадра
#define LEVELS 3    ///< уровней пирамиды сверх исходного

/// Блок памяти CMA (некэшируемый): адрес для процессора и физический для RVE.
struct CmaMem {
    MB_BLK blk;     ///< блок rockit
    void  *vir;     ///< адрес для процессора
    RK_U64 phy;     ///< физический адрес
    RK_U32 size;    ///< размер, байт
};

/// Выделить некэшируемый блок CMA и заполнить байтом fill.
static void cma_alloc(CmaMem &m, RK_U32 size, int fill = 0)
{
    RK_MPI_MMZ_Alloc(&m.blk, size, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_UNCACHEABLE);
    m.vir = RK_MPI_MB_Handle2VirAddr(m.blk);
    m.phy = RK_MPI_MB_Handle2PhysAddr(m.blk);
    m.size = size;
    memset(m.vir, fill, size);
}

/// Описать картинку w×h (серый, 1 байт на пиксель) в блоке m со смещением off.
static void make_image(IVE_IMAGE_S &img, const CmaMem &m, int w, int h, int off = 0)
{
    memset(&img, 0, sizeof(img));
    img.enType = IVE_IMAGE_TYPE_U8C1;
    img.u32Width = w;
    img.u32Height = h;
    img.au32Stride[0] = w;
    img.au64VirAddr[0] = (RK_U64)(uintptr_t)m.vir + off;
    img.au64PhyAddr[0] = m.phy + off;
}

/// Описать блок m для RVE.
static void make_mem(IVE_MEM_INFO_S &info, const CmaMem &m)
{
    memset(&info, 0, sizeof(info));
    info.u64VirAddr = (RK_U64)(uintptr_t)m.vir;
    info.u64PhyAddr = m.phy;
    info.u32Size = m.size;
}

/// Миллисекунды с момента t0.
static double ms_since(const timespec &t0)
{
    timespec t1;
    clock_gettime(CLOCK_MONOTONIC, &t1);
    return (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
}

/// Пирамида кадра: блок под уровни 1..LEVELS, описания всех уровней (0 — сам кадр).
struct Pyr {
    CmaMem levels;                  ///< уровни 1..LEVELS подряд
    IVE_IMAGE_S img[LEVELS + 1];    ///< описания уровней
};

/// Выделить пирамиду; уровень 0 — картинка в блоке frame.
static void pyr_alloc(Pyr &p, const CmaMem &frame)
{
    int total = 0;
    for (int l = 1; l <= LEVELS; l++) total += (W >> l) * (H >> l);
    cma_alloc(p.levels, total, 77);     // 77 — метка «RVE сюда не писал»
    make_image(p.img[0], frame, W, H);
    int off = 0;
    for (int l = 1; l <= LEVELS; l++) {
        make_image(p.img[l], p.levels, W >> l, H >> l, off);
        off += (W >> l) * (H >> l);
    }
}

int main(int argc, char **argv)
{
    RK_MPI_SYS_Init();
    if (RK_MPI_IVE_Init() != 0) { printf("IVE_Init failed\n"); return 1; }

    // ---- Текстура и её копия со сдвигом (dx, dy) ----
    cv::Mat big(H + 400, W + 400, CV_8UC1);
    cv::randu(big, 0, 255);
    cv::GaussianBlur(big, big, cv::Size(0, 0), 3.0);
    cv::normalize(big, big, 0, 255, cv::NORM_MINMAX);
    // Картинка сдвинулась на столько (по умолчанию — больше окна KLT); можно задать: ./rve_pyr_test dx dy
    const float DX = argc > 2 ? (float)atof(argv[1]) : 63.4f, DY = argc > 2 ? (float)atof(argv[2]) : -41.7f;
    cv::Mat a = big(cv::Rect(200, 200, W, H)).clone();
    cv::Mat M = (cv::Mat_<double>(2, 3) << 1, 0, DX, 0, 1, DY);
    cv::Mat bigb;
    cv::warpAffine(big, bigb, M, big.size(), cv::INTER_LINEAR);
    cv::Mat b = bigb(cv::Rect(200, 200, W, H)).clone();

    CmaMem fa, fb;
    cma_alloc(fa, W * H);
    cma_alloc(fb, W * H);
    memcpy(fa.vir, a.data, W * H);
    memcpy(fb.vir, b.data, W * H);

    // ---- Пирамиды ----
    IVE_PYRAMID_CTRL_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.level = LEVELS;
    int stage = RK_MPI_IVE_Pyramid_GetSize(W, H, &pc);
    printf("Pyramid_GetSize = %d (кадр %d)\n", stage, W * H);
    // У каждого кадра своя рабочая память пирамиды (иначе вторая пирамида затрёт первую).
    CmaMem mstage_a, mstage_b;
    cma_alloc(mstage_a, stage, 55);
    cma_alloc(mstage_b, stage, 55);
    printf("stage a phy 0x%llx vir %p, stage b phy 0x%llx, frame a phy 0x%llx vir %p\n",
           (unsigned long long)mstage_a.phy, mstage_a.vir, (unsigned long long)mstage_b.phy,
           (unsigned long long)fa.phy, fa.vir);

    Pyr pa, pb;
    pyr_alloc(pa, fa);
    pyr_alloc(pb, fb);
    IVE_IMAGE_S src_a = pa.img[0], src_b = pb.img[0];   // отдельная копия описания исходного кадра
    for (int l = 0; l <= LEVELS; l++)
        printf("before: level %d phy 0x%llx vir 0x%llx\n", l, (unsigned long long)pa.img[l].au64PhyAddr[0],
               (unsigned long long)pa.img[l].au64VirAddr[0]);
    IVE_HANDLE h;
    timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    make_mem(pc.stPyramidMem, mstage_a);
    int ret = RK_MPI_IVE_Pyramid_Create(&h, &src_a, pa.img, &pc, true);
    printf("Pyramid_Create ret 0x%x, %.2f ms\n", ret, ms_since(t0));
    clock_gettime(CLOCK_MONOTONIC, &t0);
    make_mem(pc.stPyramidMem, mstage_b);
    ret = RK_MPI_IVE_Pyramid_Create(&h, &src_b, pb.img, &pc, true);
    printf("Pyramid_Create ret 0x%x, %.2f ms\n", ret, ms_since(t0));
    for (int l = 0; l <= LEVELS; l++)
        printf("after:  level %d phy 0x%llx vir 0x%llx  %ux%u stride %u type %d\n", l,
               (unsigned long long)pa.img[l].au64PhyAddr[0], (unsigned long long)pa.img[l].au64VirAddr[0],
               pa.img[l].u32Width, pa.img[l].u32Height, pa.img[l].au32Stride[0], (int)pa.img[l].enType);
    // Что лежит в рабочей памяти: где кончаются метки 55.
    {
        unsigned char *s = (unsigned char *)mstage_a.vir;
        int first = -1, last = -1;
        for (int i = 0; i < stage; i++) if (s[i] != 55) { if (first < 0) first = i; last = i; }
        printf("stage a written bytes: %d..%d of %d\n", first, last, stage);
        unsigned char *lv = (unsigned char *)pa.levels.vir;
        int c = 0; for (int i = 0; i < (int)pa.levels.size; i++) c += lv[i] != 77;
        printf("our level buffer written bytes: %d of %u\n", c, pa.levels.size);
    }

    // Что получилось на уровнях: совпадает ли с уменьшением OpenCV, не изменились ли описания.
    for (int l = 0; l <= LEVELS; l++) {
        IVE_IMAGE_S &im = pa.img[l];
        cv::Mat lv((int)im.u32Height, (int)im.u32Width, CV_8UC1, (void *)(uintptr_t)im.au64VirAddr[0], im.au32Stride[0]);
        cv::Mat ref;
        cv::resize(a, ref, lv.size(), 0, 0, cv::INTER_AREA);
        printf("level %d: %ux%u stride %u  mean %.1f  |diff vs resize| %.2f  count77 %d\n", l,
               im.u32Width, im.u32Height, im.au32Stride[0], cv::mean(lv)[0], cv::norm(lv, ref, cv::NORM_L1) / lv.total(),
               (int)cv::countNonZero(lv == 77));
    }

    // ---- Точки: сетка в середине кадра ----
    std::vector<cv::Point2f> pts;
    for (int y = 200; y < H - 200; y += 100)
        for (int x = 200; x < W - 200; x += 120)
            pts.push_back(cv::Point2f(x + 0.3f, y + 0.6f));
    int n = (int)pts.size();
    printf("points %d, true shift (%.2f, %.2f)\n", n, DX, DY);

    CmaMem mprev, mnext, mstat, merr;
    cma_alloc(mprev, sizeof(IVE_POINT_S25Q7_S) * 500);
    cma_alloc(mnext, sizeof(IVE_POINT_S25Q7_S) * 500);
    cma_alloc(mstat, 4 * 500, 0xEE);    // 0xEE — метка: видно, сколько байт на точку пишет RVE
    cma_alloc(merr, 4 * 500, 0xEE);
    IVE_MEM_INFO_S iprev, inext, istat, ierr;
    make_mem(iprev, mprev);
    make_mem(inext, mnext);
    make_mem(istat, mstat);
    make_mem(ierr, merr);
    IVE_POINT_S25Q7_S *pp = (IVE_POINT_S25Q7_S *)mprev.vir, *pn = (IVE_POINT_S25Q7_S *)mnext.vir;
    for (int i = 0; i < n; i++) {
        pp[i].s25q7X = (IVE_S25Q7)(pts[i].x * 128 + 0.5f);
        pp[i].s25q7Y = (IVE_S25Q7)(pts[i].y * 128 + 0.5f);
    }

    // Подсказки: 0 — без подсказки; 1 — подсказка с ошибкой (3, -2) px; 2 — без подсказки, но next = prev.
    for (int run = 0; run < 6; run++) {
        int mode = run / 2;     // каждый режим — 2 вызова подряд с одинаковыми входами
        for (int i = 0; i < n; i++) {
            float gx = pts[i].x, gy = pts[i].y;
            if (mode == 1) { gx += DX + 3.0f; gy += DY - 2.0f; }
            pn[i].s25q7X = (IVE_S25Q7)(gx * 128 + 0.5f);
            pn[i].s25q7Y = (IVE_S25Q7)(gy * 128 + 0.5f);
        }
        memset(mstat.vir, 0xEE, mstat.size);
        memset(merr.vir, 0xEE, merr.size);
        IVE_LK_OPTICAL_FLOW_PYR_CTRL_S c;
        memset(&c, 0, sizeof(c));
        c.enOutMode = IVE_LK_OPTICAL_FLOW_PYR_OUT_MODE_BOTH;
        c.bUseInitFlow = mode == 1 ? RK_TRUE : RK_FALSE;
        c.u16PtsNum = n;
        c.u8MaxLevel = LEVELS;
        c.u0q8MinEigThr = 100;
        c.u8IterCnt = 20;
        c.u0q11Eps = 32;
        clock_gettime(CLOCK_MONOTONIC, &t0);
        ret = RK_MPI_IVE_LKOpticalFlowPyr(&h, pa.img, pb.img, &iprev, &inext, &istat, &ierr, &c, true);
        bool fin = false;
        int qret = RK_MPI_IVE_Query(h, &fin, true);
        double ms = ms_since(t0);
        printf("  query ret 0x%x finish %d\n", qret, (int)fin);
        // Ждём, пока результаты (точки, статус, ошибка) перестанут меняться 5 мс подряд.
        {
            std::vector<unsigned char> snap(mnext.size + mstat.size + merr.size), cur(snap.size());
            double t_last_change = ms_since(t0);
            for (;;) {
                memcpy(cur.data(), mnext.vir, mnext.size);
                memcpy(cur.data() + mnext.size, mstat.vir, mstat.size);
                memcpy(cur.data() + mnext.size + mstat.size, merr.vir, merr.size);
                double t = ms_since(t0);
                if (cur != snap) { snap = cur; t_last_change = t; }
                else if (t - t_last_change > 5) break;
                if (t > 500) break;
            }
            printf("  results stable after %.2f ms (call returned at %.2f ms)\n", t_last_change, ms);
        }
        unsigned int *raw = (unsigned int *)mnext.vir;
        printf("  next raw: "); for (int i = 0; i < 8; i++) printf("%08x ", raw[i]); printf("\n");
        printf("  prev raw: "); for (int i = 0; i < 8; i++) printf("%08x ", ((unsigned int *)mprev.vir)[i]); printf("\n");
        unsigned char *st = (unsigned char *)mstat.vir;
        unsigned char *er = (unsigned char *)merr.vir;
        int found = 0;
        double sx = 0, sy = 0, emax = 0;
        for (int i = 0; i < n; i++) {
            if (!st[i]) continue;
            float x = pn[i].s25q7X / 128.0f - pts[i].x, y = pn[i].s25q7Y / 128.0f - pts[i].y;
            double e = hypot(x - DX, y - DY);
            if (e > emax) emax = e;
            sx += x; sy += y; found++;
        }
        printf("\nrun %d, mode %d (%s): ret 0x%x, %.2f ms, found(st[i]!=0) %d/%d, mean shift (%.2f, %.2f), max err %.2f px\n",
               run, mode, mode == 1 ? "init flow, guess off by (3,-2)" : "no init flow", ret, ms, found, n,
               found ? sx / found : 0, found ? sy / found : 0, emax);
        printf("  status bytes: "); for (int i = 0; i < 12; i++) printf("%02x ", st[i]); printf("\n");
        printf("  err bytes:    "); for (int i = 0; i < 16; i++) printf("%02x ", er[i]); printf("\n");
        printf("  pt0: (%.2f, %.2f) -> (%.2f, %.2f)\n", pts[0].x, pts[0].y, pn[0].s25q7X / 128.0f, pn[0].s25q7Y / 128.0f);
    }

    // ==== Подсказка без LKOpticalFlowPyr: обычный LKOpticalFlow на «окнах» со сдвигом ====
    // Окно прошлого кадра начинается в (X0, Y0), окно нового — в (X0 + sx, Y0 + sy), где (sx, sy) —
    // прогноз сдвига (целые пиксели). Окна — те же кадры, только адрес начала смещён (без копий).
    // KLT ищет точку в новом окне с того же места, что в прошлом, т. е. уже со сдвигом на прогноз.
    printf("\n==== LKOpticalFlow on shifted windows ====\n");
    IVE_PYRAMID_CTRL_S pc2;
    memset(&pc2, 0, sizeof(pc2));
    pc2.level = LEVELS;
    CmaMem mpyr2, mmv;
    cma_alloc(mpyr2, RK_MPI_IVE_Pyramid_GetSize(W, H, &pc2) * 2);
    cma_alloc(mmv, sizeof(IVE_MV_S9Q7_S) * 500);
    IVE_MEM_INFO_S imv;
    make_mem(imv, mmv);
    int tests[][3] = {      // sx, sy, выравнивание ширины окна
        { 0, 0, 16 }, { 60, -40, 16 }, { 63, -42, 16 }, { 64, -42, 16 }, { 61, -40, 16 }, { 62, -40, 16 },
        { 63, -40, 16 }, { 64, -40, 16 }, { 60, -41, 16 }, { 60, -48, 16 }, { 66, -44, 16 }, { 60, -40, 1 },
        { 1, 0, 16 }, { -1, 0, 16 }, { 0, 1, 16 }, { 0, -1, 16 }, { 1, 1, 16 }, { 2, 0, 16 }, { 3, 0, 16 },
        { 4, 0, 16 }, { 8, 0, 16 }, { 16, 0, 16 }, { 17, 0, 16 }, { 0, 0, 16 },
    };
    for (auto &t : tests) {
        int sx = t[0], sy = t[1], al = t[2];
        int X0 = sx < 0 ? -sx : 0, Y0 = sy < 0 ? -sy : 0;
        int cw = (W - abs(sx)) / al * al, ch = (H - abs(sy)) / 16 * 16;   // высота — кратная 16
        IVE_IMAGE_S ip, ic;
        make_image(ip, fa, cw, ch, Y0 * W + X0);
        make_image(ic, fb, cw, ch, (Y0 + sy) * W + X0 + sx);
        ip.au32Stride[0] = ic.au32Stride[0] = W;
        for (int i = 0; i < n; i++) {
            pp[i].s25q7X = (IVE_S25Q7)((pts[i].x - X0) * 128 + 0.5f);
            pp[i].s25q7Y = (IVE_S25Q7)((pts[i].y - Y0) * 128 + 0.5f);
        }
        IVE_LK_OPTICAL_FLOW_CTRL_S c2;
        memset(&c2, 0, sizeof(c2));
        c2.u16PtsNum = n;
        c2.u0q8MinEigThr = 100;
        c2.u8IterCnt = 20;
        c2.u0q11Eps = 32;
        make_mem(c2.stMem, mpyr2);
        memset(mmv.vir, 0, mmv.size);
        clock_gettime(CLOCK_MONOTONIC, &t0);
        ret = RK_MPI_IVE_LKOpticalFlow(&h, &ip, &ic, &iprev, &imv, &c2, true);
        double ms = ms_since(t0);
        const IVE_MV_S9Q7_S *mv = (const IVE_MV_S9Q7_S *)mmv.vir;
        int found = 0;
        double emax = 0, sxm = 0, sym = 0;
        for (int i = 0; i < n; i++) {
            if (!mv[i].s32Statys) continue;
            // новое место в кадре = место в прошлом + сдвиг окна (sx, sy) + найденный KLT остаток
            double x = sx + mv[i].s9q7X / 128.0, y = sy + mv[i].s9q7Y / 128.0;
            double e = hypot(x - DX, y - DY);
            if (e > emax) emax = e;
            sxm += x; sym += y; found++;
        }
        printf("guess (%d,%d) align %d: ret 0x%x, %.2f ms, found %d/%d, mean shift (%.2f, %.2f), max err %.3f px\n",
               sx, sy, al, ret, ms, found, n, found ? sxm / found : 0, found ? sym / found : 0, emax);
    }

    // ==== Сетка опытов: истинный сдвиг = (sx + 0,3; sy + 0,2), подсказка (sx, sy) ====
    // Какие сдвиги окна RVE переносит? Для каждого случая — своя сдвинутая копия текстуры.
    printf("\n==== grid: guess = true shift rounded ====\n");
    int gx[] = { 0, 1, 2, 4, 8, 16, 32, 48, 60, 64, -1, -16, -64 };
    int gy[] = { 0, 1, -1, 16, -16, 40, -40 };
    for (int iy = 0; iy < (int)(sizeof(gy) / sizeof(gy[0])); iy++) {
        printf("sy %+4d:", gy[iy]);
        for (int ix = 0; ix < (int)(sizeof(gx) / sizeof(gx[0])); ix++) {
            int sx = gx[ix], sy = gy[iy];
            float tx = sx + 0.3f, ty = sy + 0.2f;
            cv::Mat M2 = (cv::Mat_<double>(2, 3) << 1, 0, tx, 0, 1, ty), bb;
            cv::warpAffine(big, bb, M2, big.size(), cv::INTER_LINEAR);
            cv::Mat b2 = bb(cv::Rect(200, 200, W, H)).clone();
            memcpy(fb.vir, b2.data, W * H);
            int X0 = sx < 0 ? -sx : 0, Y0 = sy < 0 ? -sy : 0;
            int wal = getenv("WAL") ? atoi(getenv("WAL")) : 16;    // кратность ширины окна
            int cw = (W - abs(sx)) / wal * wal, ch = (H - abs(sy)) & ~15;
            IVE_IMAGE_S ip, ic;
            make_image(ip, fa, cw, ch, Y0 * W + X0);
            make_image(ic, fb, cw, ch, (Y0 + sy) * W + X0 + sx);
            ip.au32Stride[0] = ic.au32Stride[0] = W;
            int m = 0;
            for (int i = 0; i < n; i++) {
                float x = pts[i].x - X0, y = pts[i].y - Y0;
                if (x < 0 || y < 0 || x > cw - 1 || y > ch - 1) continue;
                pp[m].s25q7X = (IVE_S25Q7)(x * 128 + 0.5f);
                pp[m].s25q7Y = (IVE_S25Q7)(y * 128 + 0.5f);
                m++;
            }
            IVE_LK_OPTICAL_FLOW_CTRL_S c2;
            memset(&c2, 0, sizeof(c2));
            c2.u16PtsNum = m;
            c2.u0q8MinEigThr = 100;
            c2.u8IterCnt = 20;
            c2.u0q11Eps = 32;
            make_mem(c2.stMem, mpyr2);
            memset(mmv.vir, 0, mmv.size);
            RK_MPI_IVE_LKOpticalFlow(&h, &ip, &ic, &iprev, &imv, &c2, true);
            const IVE_MV_S9Q7_S *mv = (const IVE_MV_S9Q7_S *)mmv.vir;
            int good = 0;
            for (int i = 0; i < m; i++) {
                double x = sx + mv[i].s9q7X / 128.0, y = sy + mv[i].s9q7Y / 128.0;
                good += mv[i].s32Statys && hypot(x - tx, y - ty) < 0.5;
            }
            printf(" %+d:%2d/%2d", sx, good, m);
        }
        printf("\n");
    }

    RK_MPI_IVE_Deinit();
    RK_MPI_SYS_Exit();
    return 0;
}
