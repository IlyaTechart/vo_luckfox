/**
 * @file rve_lk.cpp
 * @brief Реализация KLT на RVE (библиотека librve, интерфейс RK_MPI_IVE_*).
 *
 * Особенности RVE, которые нужно знать:
 *  - Память. RVE работает с физическими адресами, поэтому все его данные (кадры, точки,
 *    результат, рабочая память пирамиды) лежат в физически непрерывной памяти CMA
 *    (RK_MPI_MMZ_Alloc). Точки и результат — кэшируемая память: процессор
 *    синхронизирует кэш при обмене. Кадры — кэшируемая память: их пишет RGA, а читает и RVE,
 *    и процессор (поиск углов, отладочное видео); через кэш процессор читает 2 МБ намного
 *    быстрее, но перед чтением кэш нужно обновить (rve_lk_slot_mat).
 *  - Два кадра лежат в двух «ячейках» и не копируются: RGA пишет новый кадр в одну,
 *    прошлый остаётся в другой.
 *  - Координаты точек — числа с фиксированной точкой S25Q7: целое число, в котором
 *    младшие 7 бит — дробная часть. То есть значение = пиксели × 128.
 *    Пример: 10.5 пикселя → 1344.
 *  - Результат — вектор сдвига MV в формате S9Q7 (тоже × 128) и статус: 1 — нашёл, 0 — нет.
 *  - Размер картинки для LKOpticalFlow (опыт tools/rve_pyr_test.cpp, 02.11.2026): ширина и высота
 *    кратны 16, И (ширина/8)·(высота/8) — число пикселей 3-го уровня пирамиды — кратно 16.
 *    Иначе результат — мусор (точки «найдены», но не там), без всякой ошибки. Например, 1904×1072
 *    ломается, 1856×1072 и 1920×1080 — нет. Адрес начала может быть любым — поэтому «окна» со
 *    сдвигом делаются просто смещением адреса.
 *  - Для полного окна уровни хранятся вместе с ячейкой кадра. Для сдвинутых окон
 *    используется встроенное построение, учитывающее границы обоих окон.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_ive.h"
#include "rve_lk.h"

#define LEVELS 3    ///< уровней пирамиды сверх исходного (кадр /2, /4, /8), как у OpenCV

/**
 * @brief Блок памяти CMA: адрес для процессора и физический адрес для RVE.
 */
struct CmaMem {
    MB_BLK  blk;    ///< блок rockit
    void   *vir;    ///< адрес для процессора
    RK_U64  phy;    ///< физический адрес для RVE
    RK_U32  size;   ///< размер, байт
};

/**
 * @brief Экземпляр KLT на RVE: всё, что нужно для одного размера кадра.
 */
struct RveLk {
    CmaMem m_slot[3], m_pts, m_mv, m_pyr;           ///< ячейки кадров, точки, результат, пирамида
    IVE_IMAGE_S i_slot[3];                          ///< описания кадров в ячейках для RVE
    IVE_MEM_INFO_S i_pts, i_mv;                     ///< описания массивов точек и результата
    IVE_LK_OPTICAL_FLOW_CTRL_S ctrl;                ///< параметры KLT
    CmaMem cache;                                   ///< Уровни двух кадров, временный фильтр и выходы SDK.
    IVE_IMAGE_S pyr[3][LEVELS + 1], filtered;       ///< Уровень 0 ссылается на исходную ячейку.
    IVE_MEM_INFO_S flags, errors;                   ///< Отдельные области выходов SDK в cache.
    bool valid[3];                                  ///< Уровни построены после последней записи в ячейку.
    int slots;                                      ///< Две ячейки для пары, третья для резервной опоры.
    int fw, fh;                                     ///< размер кадра
};

static int n_open = 0;                              ///< сколько экземпляров открыто (RVE — один на всех)

/**
 * @brief Выделить блок памяти CMA и обнулить его.
 * @param m      куда записать описание блока
 * @param size   размер, байт
 * @return 0 — успех, -1 — ошибка
 */
static int cma_alloc(CmaMem &m, RK_U32 size)
{
    memset(&m, 0, sizeof(m));
    RK_U32 flags = RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE;
    if (!size || RK_MPI_MMZ_Alloc(&m.blk, size, flags) != 0 || !m.blk) {
        m = {};
        fprintf(stderr, "rve_lk: MMZ_Alloc(%u) failed\n", size);
        return -1;
    }
    m.vir  = RK_MPI_MB_Handle2VirAddr(m.blk);
    m.phy  = RK_MPI_MB_Handle2PhysAddr(m.blk);
    m.size = size;
    // Даже рабочая область пирамиды должна быть чистой до первого запуска DMA.
    if (m.vir && m.phy && !RK_MPI_MMZ_FlushCacheStart(m.blk, 0, size, RK_MMZ_SYNC_RW)) {
        memset(m.vir, 0, size);
        if (!RK_MPI_MMZ_FlushCacheEnd(m.blk, 0, size, RK_MMZ_SYNC_RW)) return 0;
    }
    RK_MPI_MMZ_Free(m.blk);
    m = {};
    return -1;
}

static int min_eig_thr = 100;  ///< порог «цепкости» точки для новых экземпляров (rve_lk_set_min_eig)

/**
 * @brief Описать кадр в памяти CMA для RVE (тип U8C1 — 1 байт на пиксель, серый).
 */
static void make_image(IVE_IMAGE_S &img, const CmaMem &m, int fw, int fh)
{
    memset(&img, 0, sizeof(img));
    img.enType         = IVE_IMAGE_TYPE_U8C1;
    img.u32Width       = fw;
    img.u32Height      = fh;
    img.au32Stride[0]  = fw;
    img.au64VirAddr[0] = (RK_U64)(uintptr_t)m.vir;
    img.au64PhyAddr[0] = m.phy;
}

/**
 * @brief Описать произвольный блок памяти CMA для RVE.
 */
static void make_meminfo(IVE_MEM_INFO_S &info, const CmaMem &m)
{
    memset(&info, 0, sizeof(info));
    info.u64VirAddr = (RK_U64)(uintptr_t)m.vir;
    info.u64PhyAddr = m.phy;
    info.u32Size    = m.size;
}

static void window_size(int aw, int ah, int &ww, int &wh);

/** @brief Округляет размер области CMA до границы строки кэша.
 * @param[in] bytes Полезный размер в байтах. @return Выделяемый размер в байтах.
 */
static unsigned aligned64(unsigned bytes) { return (bytes + 63u) & ~63u; }

/** @brief Описывает одну непересекающуюся область общего блока CMA.
 * @param[in] block Владелец памяти. @param[in,out] offset Следующее доступное смещение.
 * @param[in] bytes Полезная ёмкость. @return Представление памяти для SDK.
 */
static IVE_MEM_INFO_S take_region(const CmaMem &block, unsigned &offset, unsigned bytes)
{
    IVE_MEM_INFO_S region{};
    region.u64VirAddr = (uintptr_t)block.vir + offset;
    region.u64PhyAddr = block.phy + offset;
    region.u32Size = bytes;
    offset += aligned64(bytes);
    return region;
}

/** @brief Геометрия уровня Y8 с выравниванием шага строки для IVE.
 * @param[in] w Ширина уровня. @param[in] h Высота уровня. @return Описание без адресов.
 */
static IVE_IMAGE_S level_image(unsigned w, unsigned h)
{
    IVE_IMAGE_S im{};
    im.enType = IVE_IMAGE_TYPE_U8C1;
    im.u32Width = w;
    im.u32Height = h;
    im.au32Stride[0] = (w + 15) & ~15u;
    return im;
}

/** @brief Закрепляет за уровнем участок общего блока CMA.
 * @param[in,out] im Геометрия и полученные адреса.
 * @param[in] block Владелец памяти. @param[in,out] offset Указатель свободного места в байтах.
 */
static void assign_region(IVE_IMAGE_S &im, const CmaMem &block, unsigned &offset)
{
    auto mem = take_region(block, offset, im.au32Stride[0] * im.u32Height);
    im.au64VirAddr[0] = mem.u64VirAddr;
    im.au64PhyAddr[0] = mem.u64PhyAddr;
}

/** @brief Однократно размещает уровни обоих кадров и выходные массивы RVE.
 * @param[in,out] lk Экземпляр с готовыми ячейками. @return true, если кэш доступен.
 */
static bool init_pyramids(RveLk *lk)
{
    int w, h;
    window_size(lk->fw, lk->fh, w, h);
    if (w != lk->fw || !h) return false;
    const unsigned flags_size = aligned64(LK_OPTICAL_FLOW_MAX_POINT_NUM);
    const unsigned errors_size = aligned64(2 * LK_OPTICAL_FLOW_MAX_POINT_NUM);
    lk->filtered = level_image(w, h);
    unsigned bytes = aligned64(lk->filtered.au32Stride[0] * h) + flags_size + errors_size;
    for (int slot = 0; slot < lk->slots; ++slot) {
        auto &levels = lk->pyr[slot];
        for (int i = 1; i <= LEVELS; ++i) {
            levels[i] = level_image(w >> i, h >> i);
            bytes += aligned64(levels[i].au32Stride[0] * levels[i].u32Height);
        }
    }
    if (cma_alloc(lk->cache, bytes)) return false;
    unsigned offset = 0;
    assign_region(lk->filtered, lk->cache, offset);
    for (int slot = 0; slot < lk->slots; ++slot)
        for (int i = 1; i <= LEVELS; ++i)
            assign_region(lk->pyr[slot][i], lk->cache, offset);
    lk->flags = take_region(lk->cache, offset, flags_size);
    lk->errors = take_region(lk->cache, offset, errors_size);
    for (int slot = 0; slot < lk->slots; ++slot) {
        lk->pyr[slot][0] = lk->i_slot[slot];
        lk->pyr[slot][0].u32Height = h;
    }
    return true;
}

RveLk *rve_lk_open(int w, int h, bool reuse, bool spare)
{
    if (n_open == 0 && RK_MPI_IVE_Init() != 0) { fprintf(stderr, "rve_lk: IVE_Init failed\n"); return NULL; }
    n_open++;
    RveLk *lk = new RveLk();
    lk->slots = spare ? 3 : 2;
    lk->fw = w;
    lk->fh = h;

    // Сколько рабочей памяти нужно RVE под пирамиду одного кадра (у нас их два).
    IVE_PYRAMID_CTRL_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.level = LEVELS;
    RK_U32 pyr_size = RK_MPI_IVE_Pyramid_GetSize(w, h, &pc);

    // Ячейки — с запасом под NV12 (w×h×1,5): RGA может выдать NV12 вместо Y400 (см. rga_prep.cpp).
    for (int i = 0; i < lk->slots; ++i) {
        if (cma_alloc(lk->m_slot[i], w * h * 3 / 2)) {
            rve_lk_close(lk);
            return NULL;
        }
        make_image(lk->i_slot[i], lk->m_slot[i], w, h);
    }
    if (cma_alloc(lk->m_pts, sizeof(IVE_POINT_S25Q7_S) * LK_OPTICAL_FLOW_MAX_POINT_NUM) ||   // кэш — явно
        cma_alloc(lk->m_mv,  sizeof(IVE_MV_S9Q7_S) * LK_OPTICAL_FLOW_MAX_POINT_NUM) ||       // (см. rve_lk_track)
        cma_alloc(lk->m_pyr, pyr_size * 2)) {
        rve_lk_close(lk);
        return NULL;
    }

    make_meminfo(lk->i_pts, lk->m_pts);
    make_meminfo(lk->i_mv, lk->m_mv);

    // Параметры KLT — как в примере Rockchip (там же указаны аналоги OpenCV).
    IVE_LK_OPTICAL_FLOW_CTRL_S &ctrl = lk->ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.u0q8MinEigThr = (RK_U16)min_eig_thr;  // порог «цепкости» точки (OpenCV: minEigThreshold ≈ 0.001)
    ctrl.u8IterCnt     = 20;    // максимум итераций уточнения на каждом уровне пирамиды
    ctrl.u0q11Eps      = 32;    // стоп, когда шаг уточнения меньше этого (OpenCV: eps ≈ 0.03)
    make_meminfo(ctrl.stMem, lk->m_pyr);
    if (reuse && !init_pyramids(lk))
        fprintf(stderr, "rve_lk: pyramid cache unavailable, using internal LK\n");
    return lk;
}

void rve_lk_set_min_eig(int thr)
{
    min_eig_thr = thr;
}

int rve_lk_slot_fd(RveLk *lk, int slot)
{
    lk->valid[slot] = false;
    return rve_lk_slot_read_fd(lk, slot);
}

int rve_lk_slot_read_fd(RveLk *lk, int slot)
{
    return RK_MPI_MMZ_Handle2Fd(lk->m_slot[slot].blk);
}

bool rve_lk_slot_begin_write(RveLk *lk, int slot)
{
    lk->valid[slot] = false;
    return !RK_MPI_MMZ_FlushCacheStart(lk->m_slot[slot].blk, 0, lk->fw * lk->fh, RK_MMZ_SYNC_RW);
}

bool rve_lk_slot_written(RveLk *lk, int slot)
{
    return !RK_MPI_MMZ_FlushCacheEnd(lk->m_slot[slot].blk, 0, lk->fw * lk->fh, RK_MMZ_SYNC_RW);
}

cv::Mat rve_lk_slot_mat(RveLk *lk, int slot)
{
    // RGA писал в память мимо кэша процессора: убираем из кэша старые данные этой ячейки.
    int n = lk->fw * lk->fh;
    if (RK_MPI_MMZ_FlushCacheStart(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_READONLY) ||
        RK_MPI_MMZ_FlushCacheEnd(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_READONLY)) return {};
    return cv::Mat(lk->fh, lk->fw, CV_8UC1, lk->m_slot[slot].vir, lk->fw);
}

/**
 * @brief Самое большое окно не больше aw×ah, которое RVE обрабатывает правильно.
 *
 * Условие (опыт): w и h кратны 16, (w/8)·(h/8) кратно 16. Подходят три варианта кратностей
 * (w, h): (64, 16), (32, 32), (16, 64) — берём тот, где окно больше.
 */
static void window_size(int aw, int ah, int &ww, int &wh)
{
    static const int al[3][2] = { { 64, 16 }, { 32, 32 }, { 16, 64 } };
    ww = wh = 0;
    for (int i = 0; i < 3; i++) {
        int w = aw / al[i][0] * al[i][0], h = ah / al[i][1] * al[i][1];
        if (w * h > ww * wh) { ww = w; wh = h; }
    }
}

/**
 * @brief Описать окно w×h ячейки slot, начинающееся с пикселя (x0, y0) (смещение адреса, без копии).
 */
static void make_window(RveLk *lk, IVE_IMAGE_S &img, int slot, int x0, int y0, int w, int h)
{
    img = lk->i_slot[slot];
    RK_U32 off = (RK_U32)(y0 * lk->fw + x0);
    img.au64VirAddr[0] += off;
    img.au64PhyAddr[0] += off;
    img.u32Width  = w;
    img.u32Height = h;      // шаг строки (stride) остаётся шириной полного кадра
}

/** @brief Проверяет запуск и дожидается завершения одной операции RVE.
 * @param[in] rc Код запуска. @param[in] handle Дескриптор операции. @return 0 при успехе.
 */
static int wait_ive(int rc, IVE_HANDLE handle)
{
    bool done = false;
    for (int i = 0; !rc && !done && i < 1000; ++i)
        rc = RK_MPI_IVE_Query(handle, &done, true);
    if (!rc && done) return 0;
    fprintf(stderr, "rve_lk: IVE operation failed or timed out (0x%x)\n", rc);
    return -1;
}

/** @brief Строит недостающие уровни указанной ячейки фильтром и децимацией.
 * @param[in,out] lk Память экземпляра. @param[in] slot Индекс исходного кадра.
 * @return 0 при готовой пирамиде, -1 при ошибке устройства.
 */
static int prepare_pyramid(RveLk *lk, int slot)
{
    if (lk->valid[slot]) return 0;
    IVE_FILTER_CTRL_S filter{};
    const int kernel[] = {1, 4, 6, 4, 1};
    filter.u8Norm = 8;
    for (int i = 0; i < 25; ++i) filter.as8Mask[i] = kernel[i/5] * kernel[i%5];
    IVE_DMA_CTRL_S dma{};
    dma.enMode = IVE_DMA_MODE_INTERVAL_COPY;
    dma.u8HorSegSize = dma.u8VerSegRows = 2;
    dma.u8ElemSize = 1;
    auto *levels = lk->pyr[slot];
    for (int i = 0; i < LEVELS; ++i) {
        auto tmp = lk->filtered;
        tmp.u32Width = levels[i].u32Width;
        tmp.u32Height = levels[i].u32Height;
        tmp.au32Stride[0] = levels[i].au32Stride[0];
        IVE_HANDLE job{};
        int rc = RK_MPI_IVE_Filter(&job, &levels[i], &tmp, &filter, true);
        if (wait_ive(rc, job)) return -1;
        IVE_DATA_S src{}, dst{};
        if (RK_MPI_IVE_CvtImageToData(&tmp, &src) ||
            RK_MPI_IVE_CvtImageToData(&levels[i+1], &dst)) return -1;
        rc = RK_MPI_IVE_DMA(&job, &src, &dst, &dma, true);
        if (wait_ive(rc, job)) return -1;
    }
    lk->valid[slot] = true;
    return 0;
}

/** @brief Ищет точки полного окна по сохранённым уровням RVE.
 * @param[in,out] lk Буферы точек и пирамид. @param[in] prev Ячейка опоры.
 * @param[in] cur Ячейка текущего кадра. @return 0 при успехе.
 */
static int track_pyramids(RveLk *lk, int prev, int cur)
{
    if (prepare_pyramid(lk, prev) || prepare_pyramid(lk, cur)) return -1;
    IVE_LK_OPTICAL_FLOW_PYR_CTRL_S cfg{};
    cfg.enOutMode = IVE_LK_OPTICAL_FLOW_PYR_OUT_MODE_BOTH;
    cfg.u8MaxLevel = LEVELS;
    cfg.u8IterCnt = lk->ctrl.u8IterCnt;
    cfg.u0q11Eps = lk->ctrl.u0q11Eps;
    cfg.u0q8MinEigThr = lk->ctrl.u0q8MinEigThr;
    cfg.u16PtsNum = lk->ctrl.u16PtsNum;
    static_assert(sizeof(IVE_POINT_S25Q7_S) == sizeof(IVE_MV_S9Q7_S), "LK result buffer size");
    IVE_HANDLE job{};
    int rc = RK_MPI_IVE_LKOpticalFlowPyr(&job, lk->pyr[prev], lk->pyr[cur], &lk->i_pts,
        &lk->i_mv, &lk->flags, &lk->errors, &cfg, true);
    return wait_ive(rc, job);
}

int rve_lk_track(RveLk *lk, int prev_slot, int cur_slot, const std::vector<cv::Point2f> &pts, cv::Point guess,
                 std::vector<cv::Point2f> &next, std::vector<unsigned char> &status)
{
    int fw = lk->fw, fh = lk->fh;
    int n = (int)pts.size();
    if (n > LK_OPTICAL_FLOW_MAX_POINT_NUM) n = LK_OPTICAL_FLOW_MAX_POINT_NUM;
    next.assign(pts.begin(), pts.begin() + n);
    status.assign(n, 0);

    // 1. Окна. Прошлое начинается в (x0, y0), новое — в (x0 + sx, y0 + sy): так, чтобы оба
    //    поместились в кадр. Размер — общая часть, урезанная до размера, который RVE переносит.
    int sx = guess.x, sy = guess.y;
    if (abs(sx) > fw / 2 || abs(sy) > fh / 2) sx = sy = 0;     // нелепая подсказка — без неё
    int x0 = sx < 0 ? -sx : 0, y0 = sy < 0 ? -sy : 0;
    int ww, wh;
    window_size(fw - abs(sx), fh - abs(sy), ww, wh);
    IVE_IMAGE_S win_prev, win_cur;
    make_window(lk, win_prev, prev_slot, x0, y0, ww, wh);
    make_window(lk, win_cur, cur_slot, x0 + sx, y0 + sy, ww, wh);

    // 2. Точки — в координатах окна, в формате S25Q7 (× 128). Точки вне окна не отправляем.
    // Сохраняем исходные координаты для разности с выходом Pyr без повторного чтения CMA.
    IVE_POINT_S25Q7_S p[LK_OPTICAL_FLOW_MAX_POINT_NUM];
    int idx[LK_OPTICAL_FLOW_MAX_POINT_NUM]; // Соответствие между выходами RVE и исходными точками.
    int used = 0;
    for (int i = 0; i < n; i++) {
        float x = pts[i].x - x0, y = pts[i].y - y0;
        if (x < 0 || y < 0 || x > ww - 1 || y > wh - 1) continue;
        int k = used;
        p[k].s25q7X = (IVE_S25Q7)(x * 128.0f + 0.5f);
        p[k].s25q7Y = (IVE_S25Q7)(y * 128.0f + 0.5f);
        idx[used++] = i;
    }
    if (used == 0) return 0;
    lk->ctrl.u16PtsNum = (RK_U16)used;

    // 3. Кэш (найдено 09.11.2026): память «без кэша» от MMZ на деле кэшируется — RVE иногда читал строки
    //    (по 64 байта = 8 точек) от ПРОШЛОГО вызова, и результат на одних и тех же кадрах каждый раз был
    //    разным (сдвиг до нескольких пикселей у групп по 8 точек). Поэтому память точек и ответа — кэшируемая,
    //    и кэш сбрасывается явно, как у кадров: точки — вытолкнуть в память, ответ — убрать из кэша старое.
    RK_U32 n_bytes_pts = (RK_U32)(used * sizeof(IVE_POINT_S25Q7_S));
    RK_U32 n_bytes_mv = (RK_U32)(used * sizeof(IVE_MV_S9Q7_S));
    if (RK_MPI_MMZ_FlushCacheStart(lk->m_pts.blk, 0, n_bytes_pts, RK_MMZ_SYNC_RW)) return -1;
    memcpy(lk->m_pts.vir, p, n_bytes_pts);
    if (RK_MPI_MMZ_FlushCacheEnd(lk->m_pts.blk, 0, n_bytes_pts, RK_MMZ_SYNC_RW)) return -1;
    // После обнуления при выделении CPU только читает m_mv. Грязных строк в нём нет.

    // 4. Запуск и ожидание конца: bInstant = true — «blocks the next operation», а дождаться — RK_MPI_IVE_Query.
    bool cached = lk->cache.blk && sx == 0 && sy == 0;
    if (cached) {
        if (track_pyramids(lk, prev_slot, cur_slot)) return -1;
    } else {
        IVE_HANDLE job{};
        int rc = RK_MPI_IVE_LKOpticalFlow(&job, &win_prev, &win_cur, &lk->i_pts, &lk->i_mv, &lk->ctrl, true);
        if (wait_ive(rc, job)) return -1;
    }
    const unsigned offset = cached ? (unsigned)(lk->flags.u64PhyAddr - lk->cache.phy) : 0;
    if (RK_MPI_MMZ_FlushCacheStart(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_READONLY)) return -1;
    if (cached && RK_MPI_MMZ_FlushCacheStart(lk->cache.blk, offset, used, RK_MMZ_SYNC_READONLY)) {
        RK_MPI_MMZ_FlushCacheEnd(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_READONLY);
        return -1;
    }

    // 5. Результат: новое место = старое + сдвиг окон (подсказка) + найденный остаток MV (× 128).
    const IVE_MV_S9Q7_S *mv = (const IVE_MV_S9Q7_S *)lk->m_mv.vir;
    for (int k = 0; k < used; k++) {
        int i = idx[k];
        if (cached) {
            const auto *dst = (const IVE_POINT_S25Q7_S *)lk->m_mv.vir;
            const auto *flags = (const unsigned char *)(uintptr_t)lk->flags.u64VirAddr;
            status[i] = flags[k] == 1;
            if (status[i]) {
                next[i].x += (dst[k].s25q7X - p[k].s25q7X) / 128.0f;
                next[i].y += (dst[k].s25q7Y - p[k].s25q7Y) / 128.0f;
            }
            continue;
        }
        next[i].x = pts[i].x + sx + mv[k].s9q7X / 128.0f;
        next[i].y = pts[i].y + sy + mv[k].s9q7Y / 128.0f;
        status[i] = mv[k].s32Statys != 0;   // на практике 1 — нашёл, 0 — потерял
    }
    const int flags_rc = cached ? RK_MPI_MMZ_FlushCacheEnd(lk->cache.blk, offset, used, RK_MMZ_SYNC_READONLY) : 0;
    const int mv_rc = RK_MPI_MMZ_FlushCacheEnd(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_READONLY);
    return flags_rc || mv_rc ? -1 : 0;
}

void rve_lk_close(RveLk *lk)
{
    if (!lk) return;
    CmaMem *all[] = { &lk->m_slot[0], &lk->m_slot[1], &lk->m_slot[2], &lk->m_pts, &lk->m_mv, &lk->m_pyr, &lk->cache };
    for (CmaMem *m : all)
        if (m->blk) { RK_MPI_MMZ_Free(m->blk); m->blk = NULL; }
    delete lk;
    if (n_open > 0 && --n_open == 0) RK_MPI_IVE_Deinit();
}
