/** @file rve_corners.cpp
 * @brief RGA масштабирует одну плоскость Y8. RKIVE ищет углы на ней двумя вызовами SDK.
 */
#include "rve_corners.h"
#include "rga_prep.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_ive.h"

/** @brief Рабочая память детектора, принадлежит потоку KLT между запросами. */
struct CornerBuffer {
    MB_BLK block{};         ///< Дескриптор DMA.
    IVE_MEM_INFO_S mem{};   ///< Адреса и ёмкость для SDK.
};
static CornerBuffer image, candidates, work, result;
static cv::Size allocated_size; ///< Геометрия действующих буферов.

void rve_corners_close()
{
    for (auto *b : {&image, &candidates, &work, &result}) {
        if (b->block) RK_MPI_MMZ_Free(b->block);
        *b = {};
    }
    allocated_size = {};
}

/** @brief Выделяет рабочий буфер. @param[out] b Пустой владелец. @param[in] n Размер в байтах. @return Успех. */
static bool allocate(CornerBuffer &b, unsigned n)
{
    if (RK_MPI_MMZ_Alloc(&b.block, n, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE)) return false;
    b.mem.u32Size = n;
    b.mem.u64VirAddr = (uintptr_t)RK_MPI_MB_Handle2VirAddr(b.block);
    b.mem.u64PhyAddr = RK_MPI_MB_Handle2PhysAddr(b.block);
    return b.mem.u64VirAddr && b.mem.u64PhyAddr;
}

/** @brief Готовит память под два этапа Shi–Tomasi. @param[in] size Размер Y8. @return Успех. */
static bool prepare(cv::Size size)
{
    if (size == allocated_size) return true;
    rve_corners_close();
    unsigned n = size.area();
    if (!allocate(image, n) || !allocate(candidates, 2*n + sizeof(IVE_ST_CANDI_STACK_SIZE_S)) ||
        !allocate(work, n + 2*sizeof(IVE_ST_CORNER_MEM_S)) || !allocate(result, sizeof(IVE_ST_CORNER_INFO_S))) {
        rve_corners_close();
        return false;
    }
    allocated_size = size;
    return true;
}

/** @brief Дожидается операции SDK. @param[in] h Дескриптор. @return Успех. */
static bool finished(IVE_HANDLE h)
{
    bool done = false;
    while (!done)
        if (RK_MPI_IVE_Query(h, &done, true)) return false;
    return true;
}

bool rve_corners(int fd, cv::Size full, cv::Size size, cv::Mat &small, std::vector<cv::Point> &seeds)
{
    seeds.clear();
    small.release();
    if (fd < 0 || size.width < 16 || size.height < 16 || size.width > 1920 || size.height > 1080 ||
        size.width % 16 || size.height % 2 || full.width % size.width || full.height % size.height ||
        full.width / size.width != full.height / size.height || !prepare(size)) return false;
    if (rga_scale_gray(fd, full.width, full.height, RK_MPI_MMZ_Handle2Fd(image.block), size.width, size.height)) return false;

    small.create(size, CV_8UC1);
    if (RK_MPI_MMZ_FlushCacheStart(image.block, 0, image.mem.u32Size, RK_MMZ_SYNC_READONLY)) {
        small.release();
        return false;
    }
    cv::Mat(size, CV_8UC1, (void *)(uintptr_t)image.mem.u64VirAddr).copyTo(small);
    if (RK_MPI_MMZ_FlushCacheEnd(image.block, 0, image.mem.u32Size, RK_MMZ_SYNC_READONLY)) {
        small.release();
        return false;
    }
    IVE_IMAGE_S src{};
    src.enType = IVE_IMAGE_TYPE_U8C1;
    src.u32Width = src.au32Stride[0] = size.width;
    src.u32Height = size.height;
    src.au64VirAddr[0] = image.mem.u64VirAddr;
    src.au64PhyAddr[0] = image.mem.u64PhyAddr;

    IVE_HANDLE h{};
    IVE_ST_CANDI_CORNER_CTRL_S cand{};
    cand.u0q8QualityLevel = 1; // Мягкий отбор: пороги силы и формы задаёт сетка KLT.
    IVE_ST_CORNER_CTRL_S filter{};
    filter.stMem = work.mem;
    filter.u16MaxCornerNum = IVE_ST_MAX_CORNER_NUM;
    filter.u16MinDist = 2;
    if (RK_MPI_IVE_STCandiCorner(&h, &src, &candidates.mem, &cand, true) || !finished(h) ||
        RK_MPI_IVE_STCorner(&h, &src, &candidates.mem, &result.mem, &filter, true) || !finished(h)) return false;
    if (RK_MPI_MMZ_FlushCacheStart(result.block, 0, result.mem.u32Size, RK_MMZ_SYNC_READONLY)) return false;
    const auto *list = (const IVE_ST_CORNER_INFO_S *)(uintptr_t)result.mem.u64VirAddr;
    const unsigned count = list->u16CornerNum;
    if (count <= IVE_ST_MAX_CORNER_NUM) {
        seeds.reserve(count);
        for (unsigned i = 0; i < count; ++i)
            seeds.emplace_back(list->astCorner[i].u16X, list->astCorner[i].u16Y);
    }
    return !RK_MPI_MMZ_FlushCacheEnd(result.block, 0, result.mem.u32Size, RK_MMZ_SYNC_READONLY) &&
           count <= IVE_ST_MAX_CORNER_NUM;
}
