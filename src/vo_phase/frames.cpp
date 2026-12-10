/** @file frames.cpp
 * @brief Полноразмерная яркость DMA и малая копия RGA для фазовой корреляции. */
#include "tracker_frames.h"
#include "phase_size.h"
#ifdef VO_PHASE_ORTHO
#include "ortho.h"
#endif
#include "rga_prep.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_mb.h"

static MB_BLK block;       ///< Полный кадр, владелец — фазовый процесс.
static int gray_fd = -1;   ///< DMA-дескриптор блока.
static cv::Mat gray, copy; ///< Яркость полного и уменьшенного кадров.
static bool hardware_copy; ///< Разрешено уменьшение через RGA.

#ifdef VO_USE_CCORR
const char *engine_name() { return "ccorr"; }
#else
const char *engine_name() { return "phase"; }
#endif
int engine_option(const std::string &key, const char *value)
{
#ifdef VO_PHASE_ORTHO
    if (key=="phase-rectify-profile")
        return klt_lens_parse(value,phase_rectify_lens) ? 1 : -1;
    if (key=="phase-ortho-profile")
        return klt_lens_parse(value,phase_ortho_lens) ? 1 : -1;
#endif
    return 0;
}

bool engine_open(cv::Size size, bool cpu)
{
    // Прототип ZNCC измеряем с программным уменьшением.
#ifndef VO_USE_CCORR
    hardware_copy = !cpu && tracker_params()->phase_width == PHASE_DEFAULT_SIZE.width;
#endif
#ifdef VO_PHASE_ORTHO
    if (phase_ortho_lens.fx>0) hardware_copy=false;
#endif
    cv::Size target = phase_copy_size(size, tracker_params()->phase_width);
    fprintf(stderr, "vo: %s resize on %s (%dx%d)\n", engine_name(), hardware_copy ? "RGA" : "CPU", target.width, target.height);
    if (cpu) return true;
    if (RK_MPI_MMZ_Alloc(&block, size.area()*3/2, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE)) return false;
    gray_fd = RK_MPI_MMZ_Handle2Fd(block);
    void *pixels = RK_MPI_MB_Handle2VirAddr(block);
    if (gray_fd < 0 || !pixels) return false;
    gray = cv::Mat(size, CV_8UC1, pixels);
    return true;
}

int engine_next_fd() { return gray_fd; }
cv::Mat engine_gray()
{
    if (RK_MPI_MMZ_FlushCacheStart(block,0,gray.total(),RK_MMZ_SYNC_READONLY) ||
        RK_MPI_MMZ_FlushCacheEnd(block,0,gray.total(),RK_MMZ_SYNC_READONLY)) return {};
    return gray;
}
void engine_prepare(int fd, const cv::Mat &frame)
{
    if (hardware_copy && !rga_phase_copy(fd, frame.size(), copy)) {
        fprintf(stderr, "vo: phase resize on RGA failed, using CPU from this frame\n");
        hardware_copy = false;
        copy.release();
    }
}
void engine_update(const cv::Mat &frame, double t, const ImuSample *imu, cv::Rect spot)
{
    tracker_update(frame, -1, t, imu, NAN, spot, copy);
}
void engine_close()
{
    gray.release();
    copy.release();
    if (block) RK_MPI_MMZ_Free(block);
    block = nullptr;
    gray_fd = -1;
}
