/** @file phase_hw_probe.cpp
 * @brief Стоимость DMA и свёртки 5×5 на RV1106. Запуск phase_hw_probe под блокировкой vo-session.
 */
#include <algorithm>
#include <vector>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <arm_neon.h>
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_ive.h"

/** @brief Время для коротких заданий. @return Микросекунды. */
static double now_us()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    return ts.tv_sec*1e6+ts.tv_nsec*1e-3;
}

/** @brief Описание плоскости без дополнения строк.
 * @param block Блок CMA. @param w,h Размеры. @return Изображение для RVE. */
static IVE_IMAGE_S plane(MB_BLK block, int w, int h)
{
    IVE_IMAGE_S img{};
    img.enType=IVE_IMAGE_TYPE_U8C1;
    img.u32Width=img.au32Stride[0]=w;
    img.u32Height=h;
    img.au64VirAddr[0]=(uintptr_t)RK_MPI_MB_Handle2VirAddr(block);
    img.au64PhyAddr[0]=RK_MPI_MB_Handle2PhysAddr(block);
    return img;
}

/** @brief Операция RVE с обязательным ожиданием.
 * @param a,b Вход и выход. @param filter Выбор фильтра вместо копирования. @return Успех. */
static bool run_ive(IVE_IMAGE_S &a, IVE_IMAGE_S &b, bool filter)
{
    IVE_HANDLE job{};
    int rc;
    if (filter) {
        IVE_FILTER_CTRL_S ctrl{};
        const int kernel[]={1,4,6,4,1};
        ctrl.u8Norm=8;
        for (int i=0; i<25; ++i) ctrl.as8Mask[i]=kernel[i/5]*kernel[i%5];
        rc=RK_MPI_IVE_Filter(&job,&a,&b,&ctrl,true);
    } else {
        IVE_DMA_CTRL_S ctrl{};
        ctrl.enMode=IVE_DMA_MODE_DIRECT_COPY;
        IVE_DATA_S src{},dst{};
        if (RK_MPI_IVE_CvtImageToData(&a,&src) || RK_MPI_IVE_CvtImageToData(&b,&dst)) return false;
        rc=RK_MPI_IVE_DMA(&job,&src,&dst,&ctrl,true);
    }
    bool done=false;
    for (int k=0; k<1000 && !rc && !done; ++k) rc=RK_MPI_IVE_Query(job,&done,true);
    return !rc && done;
}

/** @brief Ядро [1,4,6,4,1] без округления между проходами.
 * @param a,b,c,d,e Пять соседних значений. @return Взвешенная сумма. */
static inline uint16x8_t kernel5(uint16x8_t a,uint16x8_t b,uint16x8_t c,uint16x8_t d,uint16x8_t e)
{
    uint16x8_t t=vaddq_u16(vaddq_u16(a,e),vshlq_n_u16(vaddq_u16(b,d),2));
    return vmlaq_n_u16(t,c,6);
}

/** @brief Контрольный расчёт на CPU. Для свёртки сравнивается внутренняя область.
 * @param src,dst,t Вход, выход и промежуточная плоскость.
 * @param w,h Размеры. @param filter Выполнять свёртку. */
static void cpu(const unsigned char *src,unsigned char *dst,unsigned short *t,int w,int h,bool filter)
{
    if (!filter) {
        for (int i=0; i<w*h; i+=16) vst1q_u8(dst+i,vld1q_u8(src+i));
        return;
    }
    // Последний вектор перекрывает предыдущий, исключая чтение за правой границей.
    for (int y=0; y<h; ++y) {
        for (int x=2; x<w-2; x+=8) {
            const int i=y*w+std::min(x,w-10);
            const unsigned char *p=src+i;
            vst1q_u16(t+i,kernel5(vmovl_u8(vld1_u8(p-2)),vmovl_u8(vld1_u8(p-1)),
                                  vmovl_u8(vld1_u8(p)),vmovl_u8(vld1_u8(p+1)),vmovl_u8(vld1_u8(p+2))));
        }
    }
    for (int y=2; y<h-2; ++y) {
        for (int x=2; x<w-2; x+=8) {
            const int i=y*w+std::min(x,w-10);
            const unsigned short *p=t+i;
            uint16x8_t v=kernel5(vld1q_u16(p-2*w),vld1q_u16(p-w),vld1q_u16(p),
                                 vld1q_u16(p+w),vld1q_u16(p+2*w));
            vst1_u8(dst+i,vrshrn_n_u16(v,8));
        }
    }
}

/** @brief Измерить вызов, ожидание и получение данных из CMA на устойчивом входе.
 * @param in,out Блоки CMA. @param w,h Размеры, кратные 16.
 * @param filter Тип операции. @return Успех и допустимая погрешность округления. */
static bool probe(MB_BLK in,MB_BLK out,int w,int h,bool filter)
{
    const int n=w*h;
    IVE_IMAGE_S a=plane(in,w,h), b=plane(out,w,h);
    if (!a.au64VirAddr[0] || !a.au64PhyAddr[0] || !b.au64VirAddr[0] || !b.au64PhyAddr[0]) return false;
    auto *src=(unsigned char *)(uintptr_t)a.au64VirAddr[0];
    auto *dst=(unsigned char *)(uintptr_t)b.au64VirAddr[0];
    if (RK_MPI_MMZ_FlushCacheStart(in,0,n,RK_MMZ_SYNC_RW)) return false;
    for (int i=0; i<n; ++i) src[i]=(i*37u+(i>>3)*127u)%251;
    std::vector<unsigned char> input(src,src+n), ref(n), result(n);
    if (RK_MPI_MMZ_FlushCacheEnd(in,0,n,RK_MMZ_SYNC_RW)) return false;
    std::vector<unsigned short> t(n);
    const int runs=31;
    double sw[runs],hw[runs],readback[runs];
    int worst=0;
    for (int i=0; i<runs; ++i) {
        const double start=now_us();
        cpu(input.data(),ref.data(),t.data(),w,h,filter);
        const double mid=now_us();
        if (!run_ive(a,b,filter)) return false;
        const double ready=now_us();
        if (RK_MPI_MMZ_FlushCacheStart(out,0,n,RK_MMZ_SYNC_READONLY)) return false;
        memcpy(result.data(),dst,n);
        if (RK_MPI_MMZ_FlushCacheEnd(out,0,n,RK_MMZ_SYNC_READONLY)) return false;
        sw[i]=mid-start;
        hw[i]=ready-mid;
        readback[i]=now_us()-mid;
        int pad=filter ? 2 : 0;
        for (int y=pad; y<h-pad; ++y)
            for (int x=pad; x<w-pad; ++x)
                worst=std::max(worst,std::abs(int(ref[y*w+x])-result[y*w+x]));
    }
    for (auto *v : {sw,hw,readback}) std::sort(v,v+runs);
    printf("%s %dx%d CPU=%.2f IVE=%.2f with_read=%.2f us max_diff=%d\n",
           filter?"filter":"copy",w,h,sw[15],hw[15],readback[15],worst);
    return worst<=int(filter);
}

/** @brief Запустить пробы и освободить ресурсы. @return Ноль при успешной проверке. */
int main()
{
    if (RK_MPI_SYS_Init()) return 1;
    MB_BLK in=nullptr,out=nullptr;
    const unsigned flags=RK_MMZ_ALLOC_TYPE_CMA|RK_MMZ_ALLOC_CACHEABLE;
    const bool ive=RK_MPI_IVE_Init()==0;
    bool ok=ive && !RK_MPI_MMZ_Alloc(&in,1024*576,flags) && !RK_MPI_MMZ_Alloc(&out,1024*576,flags);
    if (ok) {
        for (int w : {64,128,256,384,512,768,1024})
            for (bool filter : {false,true})
                if (!probe(in,out,w,((w*9/16+15)/16)*16,filter)) ok=false;
    }
    if (out) RK_MPI_MMZ_Free(out);
    if (in) RK_MPI_MMZ_Free(in);
    if (ive) RK_MPI_IVE_Deinit();
    RK_MPI_SYS_Exit();
    return ok ? 0 : 2;
}
