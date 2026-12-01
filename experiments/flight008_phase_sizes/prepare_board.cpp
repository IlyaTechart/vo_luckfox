/** @file prepare_board.cpp
 * @brief Готовит на RV1106 малые копии одинаковых декодированных кадров через штатный rga_scale_gray.
 */
#include "rga_prep.h"
#include "laser_spot.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include <cstdio>

/** @brief Читает кадры Y 1920×1080 из stdin, сохраняет обе копии и маску луча по порядку кадров.
 * @return Ноль после EOF на границе кадра. */
int main()
{
    const unsigned bytes = 1920*1080;
    MB_BLK full=nullptr, mid=nullptr, small=nullptr;
    if (RK_MPI_SYS_Init() || RK_MPI_MMZ_Alloc(&full,bytes,RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE) ||
        RK_MPI_MMZ_Alloc(&mid,320*180,RK_MMZ_ALLOC_TYPE_CMA) ||
        RK_MPI_MMZ_Alloc(&small,128*72,RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE)) return 1;
    cv::Mat gray(1080,1920,CV_8U,RK_MPI_MB_Handle2VirAddr(full));
    auto dst=RK_MPI_MB_Handle2VirAddr(small);
    int fd=RK_MPI_MMZ_Handle2Fd(full), midfd=RK_MPI_MMZ_Handle2Fd(mid), dstfd=RK_MPI_MMZ_Handle2Fd(small);
    FILE *files[]={fopen("copy64.bin","wb"),fopen("copy128.bin","wb")};
    if (!files[0] || !files[1]) return 2;
    int count=0;
    for (;;) {
        if (RK_MPI_MMZ_FlushCacheStart(full,0,bytes,RK_MMZ_SYNC_WRITEONLY)) return 3;
        size_t n=fread(gray.data,1,bytes,stdin);
        if (RK_MPI_MMZ_FlushCacheEnd(full,0,bytes,RK_MMZ_SYNC_WRITEONLY)) return 4;
        if (!n && feof(stdin)) break;
        if (n!=bytes) return 5;
        auto spot=m01_spot(gray);
        int rect[]={spot.x,spot.y,spot.width,spot.height};
        if (rga_scale_gray(fd,1920,1080,midfd,320,180)) return 6;
        for (int k=0;k<2;++k) {
            int w=64<<k, h=36<<k;
            if (rga_scale_gray(midfd,320,180,dstfd,w,h) ||
                RK_MPI_MMZ_FlushCacheStart(small,0,w*h,RK_MMZ_SYNC_READONLY) ||
                fwrite(rect,sizeof(rect),1,files[k])!=1 || fwrite(dst,w*h,1,files[k])!=1 ||
                RK_MPI_MMZ_FlushCacheEnd(small,0,w*h,RK_MMZ_SYNC_READONLY)) return 7;
        }
        if ((++count % 500)==0) fprintf(stderr,"frames %d\n",count);
    }
    if (fclose(files[0]) || fclose(files[1])) return 8;
    fprintf(stderr,"complete %d\n",count);
    RK_MPI_MMZ_Free(small); RK_MPI_MMZ_Free(mid); RK_MPI_MMZ_Free(full); RK_MPI_SYS_Exit();
}
