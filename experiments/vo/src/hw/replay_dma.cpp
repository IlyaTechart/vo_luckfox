/** @file replay_dma.cpp
 * @brief Передача Y400 из TCP через DMA-BUF и RGA на вход бортового трекера.
 * Используется ARM-сборкой vo_replay. Вход уже содержит яркость без цветовых каналов.
 */
#include "replay_dma.h"
#include "rga_prep.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_mmz.h"
#include <cstdio>
#include <initializer_list>

/** @brief Один блок кэшируемой памяти CMA, общий для процессора и RGA. */
struct ReplayPlane {
    MB_BLK block = nullptr;       ///< Владелец памяти, включая fd.
    int fd = -1;                  ///< DMA-BUF для передачи в RGA.
    unsigned char *cpu = nullptr; ///< Отображение для ARM.
    bool mapped = false;          ///< Открыт интервал CPU между Start и End.
};

static ReplayPlane source, target; ///< Вход сокета и выход RGA соответственно.
static cv::Size size_y;            ///< Шаг равен ширине в байтах.
static bool started;              ///< MPI успешно запущен этим модулем.

/** @brief Создаёт непрерывный блок и получает его дескрипторы.
 * @param[out] plane Владелец. Даже при частичной ошибке его освободит close.
 * @return true при доступности обоих представлений.
 */
static bool allocate_plane(ReplayPlane &plane)
{
    const unsigned flags = RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE;
    if (RK_MPI_MMZ_Alloc(&plane.block, size_y.area(), flags) || !plane.block) return false;
    plane.fd = RK_MPI_MMZ_Handle2Fd(plane.block);
    plane.cpu = static_cast<unsigned char *>(RK_MPI_MMZ_Handle2VirAddr(plane.block));
    return plane.fd >= 0 && plane.cpu;
}

/** @brief Открывает доступ к памяти CPU или возвращает владение RGA.
 * @param plane Буфер. @param begin true перед первым доступом CPU, false после последнего.
 * @param access Направление обмена MMZ. @return true при успешной синхронизации.
 */
static bool sync_plane(ReplayPlane &plane, bool begin, unsigned access)
{
    if (!plane.block || plane.mapped == begin) return false;
    const int rc = begin ? RK_MPI_MMZ_FlushCacheStart(plane.block, 0, size_y.area(), access)
                         : RK_MPI_MMZ_FlushCacheEnd(plane.block, 0, size_y.area(), access);
    if (rc) {
        std::fprintf(stderr, "replay_dma: MMZ sync begin=%d access=%u failed (%d)\n", begin, access, rc);
        return false;
    }
    plane.mapped = begin;
    return true;
}

unsigned char *replay_dma_begin()
{
    if (target.mapped && !sync_plane(target, false, RK_MMZ_SYNC_READONLY)) return nullptr;
    return sync_plane(source, true, RK_MMZ_SYNC_RW) ? source.cpu : nullptr;
}

cv::Mat replay_dma_finish()
{
    if (!sync_plane(source, false, RK_MMZ_SYNC_RW)) return {};
    // Как на выходе захвата, трекер получает Y в собственной DMA-ячейке. Сохраняем
    // геометрию 1:1, чтобы интегральное уменьшение 15×15 было тем же, что на ПК.
    const int w = size_y.width, h = size_y.height;
    if (rga_scale_gray(source.fd, w, h, target.fd, w, h) ||
        !sync_plane(target, true, RK_MMZ_SYNC_READONLY)) return {};
    return cv::Mat(size_y, CV_8UC1, target.cpu);
}

/** @brief До замеров проверяет все уровни яркости и отсутствие хвоста предыдущего кадра.
 * @return true при точном воспроизведении двух различных тестовых плоскостей.
 */
static bool verify_planes()
{
    for (int pass = 0; pass < 2; ++pass) {
        unsigned char *p = replay_dma_begin();
        if (!p) return false;
        for (int i = 0; i < size_y.area(); ++i)
            p[i] = static_cast<unsigned char>(i + (i >> 8) + 137 * pass);
        const cv::Mat y = replay_dma_finish();
        if (y.empty()) return false;
        // Эталон вычисляем заново, чтобы одинаково устаревшие вход и выход не прошли тест.
        for (int i = 0; i < size_y.area(); ++i)
            if (y.data[i] != static_cast<unsigned char>(i + (i >> 8) + 137 * pass)) return false;
    }
    return sync_plane(target, false, RK_MMZ_SYNC_READONLY);
}

bool replay_dma_open(cv::Size size)
{
    if (started || size != cv::Size(1920,1080) || RK_MPI_SYS_Init()) return false;
    started = true;
    size_y = size;
    if (!allocate_plane(source) || !allocate_plane(target) || !verify_planes()) {
        std::fprintf(stderr, "replay_dma: CMA or RGA Y400 identity test failed\n");
        replay_dma_close();
        return false;
    }
    std::fprintf(stderr, "replay_dma: RGA Y400 %dx%d, CACHEABLE CMA, 2 exact frames\n",
                 size.width, size.height);
    return true;
}

void replay_dma_close()
{
    if (!started) return;
    if (source.mapped) sync_plane(source, false, RK_MMZ_SYNC_RW);
    if (target.mapped) sync_plane(target, false, RK_MMZ_SYNC_READONLY);
    for (auto *plane : {&target, &source}) {
        if (plane->block && RK_MPI_MMZ_Free(plane->block))
            std::fprintf(stderr, "replay_dma: MMZ free failed\n");
        *plane = {};
    }
    if (RK_MPI_SYS_Exit()) std::fprintf(stderr, "replay_dma: MPI exit failed\n");
    started = false;
}
