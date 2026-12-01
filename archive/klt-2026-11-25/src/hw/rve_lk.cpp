/**
 * @file rve_lk.cpp
 * @brief Реализация KLT на RVE (библиотека librve, интерфейс RK_MPI_IVE_*).
 *
 * Особенности RVE, которые нужно знать:
 *  - Память. RVE работает с физическими адресами, поэтому все его данные (кадры, точки,
 *    результат, рабочая память пирамиды) лежат в физически непрерывной памяти CMA
 *    (RK_MPI_MMZ_Alloc). Точки и результат — некэшируемая память: их мало, процессор
 *    пишет и читает их напрямую. Кадры — кэшируемая память: их пишет RGA, а читает и RVE,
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
 *  - LKOpticalFlowPyr (KLT по готовым пирамидам, с подсказкой для каждой точки) на опыте
 *    даёт непредсказуемый результат (точки то не меняются, то мусор, статус через раз),
 *    поэтому не используется.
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
    CmaMem m_slot[2], m_pts, m_mv, m_pyr;           ///< ячейки кадров, точки, результат, пирамида
    IVE_IMAGE_S i_slot[2];                          ///< описания кадров в ячейках для RVE
    IVE_MEM_INFO_S i_pts, i_mv;                     ///< описания массивов точек и результата
    IVE_LK_OPTICAL_FLOW_CTRL_S ctrl;                ///< параметры KLT
    int fw, fh;                                     ///< размер кадра
};

static int n_open = 0;                              ///< сколько экземпляров открыто (RVE — один на всех)

/**
 * @brief Выделить блок памяти CMA и обнулить его.
 * @param m      куда записать описание блока
 * @param size   размер, байт
 * @param cached 1 — кэшируемая память, кэш сбрасывается явно (кадры, точки, ответ); 0 — «некэшируемая» (пирамида)
 * @return 0 — успех, -1 — ошибка
 */
static int cma_alloc(CmaMem &m, RK_U32 size, int cached = 0)
{
    memset(&m, 0, sizeof(m));
    RK_U32 flags = RK_MMZ_ALLOC_TYPE_CMA | (cached ? RK_MMZ_ALLOC_CACHEABLE : RK_MMZ_ALLOC_UNCACHEABLE);
    if (RK_MPI_MMZ_Alloc(&m.blk, size, flags) != 0) {
        fprintf(stderr, "rve_lk: MMZ_Alloc(%u) failed\n", size);
        return -1;
    }
    m.vir  = RK_MPI_MB_Handle2VirAddr(m.blk);
    m.phy  = RK_MPI_MB_Handle2PhysAddr(m.blk);
    m.size = size;
    memset(m.vir, 0, size);
    if (cached) {   // вытолкнуть нули из кэша в память, чтобы потом они не затёрли кадр от RGA
        RK_MPI_MMZ_FlushCacheStart(m.blk, 0, size, RK_MMZ_SYNC_RW);
        RK_MPI_MMZ_FlushCacheEnd(m.blk, 0, size, RK_MMZ_SYNC_RW);
    }
    return 0;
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

RveLk *rve_lk_open(int w, int h)
{
    if (n_open == 0 && RK_MPI_IVE_Init() != 0) { fprintf(stderr, "rve_lk: IVE_Init failed\n"); return NULL; }
    n_open++;
    RveLk *lk = new RveLk();
    lk->fw = w;
    lk->fh = h;

    // Сколько рабочей памяти нужно RVE под пирамиду одного кадра (у нас их два).
    IVE_PYRAMID_CTRL_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.level = LEVELS;
    RK_U32 pyr_size = RK_MPI_IVE_Pyramid_GetSize(w, h, &pc);

    // Ячейки — с запасом под NV12 (w×h×1,5): RGA может выдать NV12 вместо Y400 (см. rga_prep.cpp).
    if (cma_alloc(lk->m_slot[0], w * h * 3 / 2, 1) || cma_alloc(lk->m_slot[1], w * h * 3 / 2, 1) ||
        cma_alloc(lk->m_pts, sizeof(IVE_POINT_S25Q7_S) * LK_OPTICAL_FLOW_MAX_POINT_NUM, 1) ||   // кэш — явно
        cma_alloc(lk->m_mv,  sizeof(IVE_MV_S9Q7_S) * LK_OPTICAL_FLOW_MAX_POINT_NUM, 1) ||       // (см. rve_lk_track)
        cma_alloc(lk->m_pyr, pyr_size * 2)) {
        rve_lk_close(lk);
        return NULL;
    }

    make_image(lk->i_slot[0], lk->m_slot[0], w, h);
    make_image(lk->i_slot[1], lk->m_slot[1], w, h);
    make_meminfo(lk->i_pts, lk->m_pts);
    make_meminfo(lk->i_mv, lk->m_mv);

    // Параметры KLT — как в примере Rockchip (там же указаны аналоги OpenCV).
    IVE_LK_OPTICAL_FLOW_CTRL_S &ctrl = lk->ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.u0q8MinEigThr = (RK_U16)min_eig_thr;  // порог «цепкости» точки (OpenCV: minEigThreshold ≈ 0.001)
    ctrl.u8IterCnt     = 20;    // максимум итераций уточнения на каждом уровне пирамиды
    ctrl.u0q11Eps      = 32;    // стоп, когда шаг уточнения меньше этого (OpenCV: eps ≈ 0.03)
    make_meminfo(ctrl.stMem, lk->m_pyr);
    return lk;
}

void rve_lk_set_min_eig(int thr)
{
    min_eig_thr = thr;
}

int rve_lk_slot_fd(RveLk *lk, int slot)
{
    return RK_MPI_MMZ_Handle2Fd(lk->m_slot[slot].blk);
}

void rve_lk_slot_written(RveLk *lk, int slot)
{
    // RK_MMZ_SYNC_RW: записанные процессором строки кэша уходят в память.
    int n = lk->fw * lk->fh;
    RK_MPI_MMZ_FlushCacheStart(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_RW);
    RK_MPI_MMZ_FlushCacheEnd(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_RW);
}

cv::Mat rve_lk_slot_mat(RveLk *lk, int slot)
{
    // RGA писал в память мимо кэша процессора: убираем из кэша старые данные этой ячейки.
    int n = lk->fw * lk->fh;
    RK_MPI_MMZ_FlushCacheStart(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_READONLY);
    RK_MPI_MMZ_FlushCacheEnd(lk->m_slot[slot].blk, 0, n, RK_MMZ_SYNC_READONLY);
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
    IVE_POINT_S25Q7_S *p = (IVE_POINT_S25Q7_S *)lk->m_pts.vir;
    std::vector<int> idx;           // idx[k] — номер точки в pts для k-й отправленной
    idx.reserve(n);
    for (int i = 0; i < n; i++) {
        float x = pts[i].x - x0, y = pts[i].y - y0;
        if (x < 0 || y < 0 || x > ww - 1 || y > wh - 1) continue;
        int k = (int)idx.size();
        p[k].s25q7X = (IVE_S25Q7)(x * 128.0f + 0.5f);
        p[k].s25q7Y = (IVE_S25Q7)(y * 128.0f + 0.5f);
        idx.push_back(i);
    }
    if (idx.empty()) return 0;
    lk->ctrl.u16PtsNum = (RK_U16)idx.size();

    // 3. Кэш (найдено 09.11.2026): память «без кэша» от MMZ на деле кэшируется — RVE иногда читал строки
    //    (по 64 байта = 8 точек) от ПРОШЛОГО вызова, и результат на одних и тех же кадрах каждый раз был
    //    разным (сдвиг до нескольких пикселей у групп по 8 точек). Поэтому память точек и ответа — кэшируемая,
    //    и кэш сбрасывается явно, как у кадров: точки — вытолкнуть в память, ответ — убрать из кэша старое.
    RK_U32 n_bytes_pts = (RK_U32)(idx.size() * sizeof(IVE_POINT_S25Q7_S));
    RK_U32 n_bytes_mv = (RK_U32)(idx.size() * sizeof(IVE_MV_S9Q7_S));
    RK_MPI_MMZ_FlushCacheStart(lk->m_pts.blk, 0, n_bytes_pts, RK_MMZ_SYNC_RW);
    RK_MPI_MMZ_FlushCacheEnd(lk->m_pts.blk, 0, n_bytes_pts, RK_MMZ_SYNC_RW);
    RK_MPI_MMZ_FlushCacheStart(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_RW);     // ни одной «грязной» строки поверх ответа
    RK_MPI_MMZ_FlushCacheEnd(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_RW);

    // 4. Запуск и ожидание конца: bInstant = true — «blocks the next operation», а дождаться — RK_MPI_IVE_Query.
    IVE_HANDLE handle;
    int ret = RK_MPI_IVE_LKOpticalFlow(&handle, &win_prev, &win_cur, &lk->i_pts, &lk->i_mv, &lk->ctrl, true);
    if (ret != 0) { fprintf(stderr, "rve_lk: LKOpticalFlow failed 0x%x\n", ret); return -1; }
    bool done = false;
    for (int k = 0; !done && k < 1000; k++) {
        ret = RK_MPI_IVE_Query(handle, &done, true);
        if (ret != 0) { fprintf(stderr, "rve_lk: IVE_Query failed 0x%x\n", ret); return -1; }
    }
    if (!done) { fprintf(stderr, "rve_lk: LKOpticalFlow did not finish\n"); return -1; }
    RK_MPI_MMZ_FlushCacheStart(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_READONLY);   // читать ответ из памяти
    RK_MPI_MMZ_FlushCacheEnd(lk->m_mv.blk, 0, n_bytes_mv, RK_MMZ_SYNC_READONLY);

    // 5. Результат: новое место = старое + сдвиг окон (подсказка) + найденный остаток MV (× 128).
    const IVE_MV_S9Q7_S *mv = (const IVE_MV_S9Q7_S *)lk->m_mv.vir;
    for (int k = 0; k < (int)idx.size(); k++) {
        int i = idx[k];
        next[i].x = pts[i].x + sx + mv[k].s9q7X / 128.0f;
        next[i].y = pts[i].y + sy + mv[k].s9q7Y / 128.0f;
        status[i] = mv[k].s32Statys != 0;   // на практике 1 — нашёл, 0 — потерял
    }
    return 0;
}

void rve_lk_close(RveLk *lk)
{
    if (!lk) return;
    CmaMem *all[] = { &lk->m_slot[0], &lk->m_slot[1], &lk->m_pts, &lk->m_mv, &lk->m_pyr };
    for (CmaMem *m : all)
        if (m->blk) { RK_MPI_MMZ_Free(m->blk); m->blk = NULL; }
    delete lk;
    if (n_open > 0 && --n_open == 0) RK_MPI_IVE_Deinit();
}
