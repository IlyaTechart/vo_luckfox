/** @file frames.cpp
 * @brief Подготовка кадров для бортовых процессов vo_phase, vo_klt и vo_ccorr. */
#include "tracker_frames.h"
#include "phase_size.h"
#include "phase_masked.h"
#include "ortho_method.h"
#ifdef VO_ORTHO_KLT
#include "../vo_klt/ortho_lk.h"
#endif
#ifdef VO_RVE_ORTHO
#include "rve_lk.h"
#include <cstdlib>
#endif
#ifdef VO_PHASE_ORTHO
#include "ortho.h"
#endif
#include "rga_prep.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_mb.h"

static MB_BLK block;       ///< Полный кадр, принадлежит процессу трекера.
static int gray_fd = -1;   ///< DMA-дескриптор блока.
static cv::Mat gray, copy; ///< Яркость полного и уменьшенного кадров.
static bool hardware_copy; ///< Разрешено уменьшение через RGA.
#ifdef VO_RVE_ORTHO
static int rve_min_eig = 40; ///< Порог «цепкости» точки, общий с vo.cfg.
#endif

/** @brief Название измерителя сдвига. @return Имя режима для журнала полёта. */
const char *engine_name()
{
    if (ortho_method()==VO_KLT) return "klt";
    if (ortho_method()==VO_CCORR) return "ccorr";
    return "phase";
}

/** @brief Применить профиль объектива или порог RVE перед запуском MPI.
 * @param key Имя настройки. @param value Значение из конфигурации.
 * @return 1 для принятой настройки, 0 для чужой, -1 при ошибке.
 */
int engine_option(const std::string &key, const char *value)
{
#ifdef VO_PHASE_ORTHO
    if (key=="phase-rectify-profile")
        return klt_lens_parse(value,phase_rectify_lens) ? 1 : -1;
    if (key=="phase-ortho-profile")
        return klt_lens_parse(value,phase_ortho_lens) ? 1 : -1;
#endif
#ifdef VO_RVE_ORTHO
    if (key=="rve-mineig") {
        char *end=nullptr;
        const long threshold=std::strtol(value,&end,10);
        if (!*value || *end || threshold<0 || threshold>65535) return -1;
        rve_min_eig=int(threshold);
        return 1;
    }
#endif
    return 0;
}

/** @brief Подготовить измеритель после запуска MPI.
 * @param size Размер исходной яркости. @param cpu Подготавливать яркость на ЦП.
 * @return true при успешном выделении всех требуемых буферов.
 */
bool engine_open(cv::Size size, bool cpu)
{
    const int width=tracker_params()->phase_width;
#ifdef VO_ORTHO_KLT
    // Поле RVE 128×128 должно вместить всю карту после выравнивания.
    if (width>128) {
        fprintf(stderr,"vo: ortho KLT requires -phase-width <= 128\n");
        return false;
    }
#ifdef VO_RVE_ORTHO
    // -cpu меняет только подготовку яркости. Начальный перенос KLT измеряет RVE.
    rve_lk_set_min_eig(rve_min_eig);
#endif
    if (!ortho_lk_open()) {
        fprintf(stderr,"vo: ortho KLT initialization failed\n");
        return false;
    }
#endif
    const cv::Size target=phase_source_size(size,width);
    hardware_copy=!cpu && width==PHASE_DEFAULT_SIZE.width && target==PHASE_DEFAULT_SIZE;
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
/** @brief Освободить ресурсы RVE и MMZ до завершения MPI, в том числе при ошибке старта. */
void engine_close()
{
#ifdef VO_ORTHO_KLT
    ortho_lk_close();
#endif
    gray.release();
    copy.release();
    if (block) RK_MPI_MMZ_Free(block);
    block = nullptr;
    gray_fd = -1;
}
