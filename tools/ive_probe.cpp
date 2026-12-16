/** @file ive_probe.cpp
 * @brief Сравнение RVE и CPU на одинаковых полях 128×128 без камеры и файлов полёта.
 * На свободной плате запустить flock -n /run/vo-session.lock ./ive_probe.
 * Время включает вызов драйвера, ожидание и чтение результата через MMZ.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <unistd.h>
#include "rk_mpi_sys.h"
#include "rk_mpi_mmz.h"
#include "rk_mpi_ive.h"

namespace {
constexpr int side = 128; ///< Размер поля кратен геометрии RVE.
constexpr int pixels = side * side; ///< Число отсчётов яркости.
constexpr int tile = 8; ///< Сторона окна SAD.
constexpr int blocks = pixels / (tile * tile); ///< Число сумм разности.
constexpr int repeat = 11; ///< Повторы после прогрева.
constexpr int step = 16; ///< Размер клетки синтетической мишени.
constexpr int known = (side / step - 1) * (side / step - 1); ///< Истинные пересечения.

/** @brief Физический блок и описание его области RVE. */
struct Block {
    MB_BLK handle; ///< Дескриптор MMZ.
    IVE_MEM_INFO_S mem; ///< Адреса и размер.
};

static Block first, second, sad, ncc, candidates, scratch, corners; ///< Блоки одной серии.
static unsigned char x[pixels], y[pixels]; ///< Входы эталонного вычисления на ARM.

/** @brief Время от запуска монотонного таймера. @return Микросекунды. */
static double now()
{
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e6 + ts.tv_nsec * .001;
}

/** @brief Выделяет непрерывную память отдельно для каждого входа и выхода.
 * @param b Владелец памяти. @param bytes Длина области. @return Готовность блока.
 */
static bool alloc(Block &b, unsigned bytes)
{
    if (RK_MPI_MMZ_Alloc(&b.handle, bytes, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE) || !b.handle)
        return false;
    b.mem.u32Size = bytes;
    b.mem.u64VirAddr = (uintptr_t)RK_MPI_MMZ_Handle2VirAddr(b.handle);
    b.mem.u64PhyAddr = RK_MPI_MMZ_Handle2PhysAddr(b.handle);
    return b.mem.u64VirAddr && b.mem.u64PhyAddr;
}

/** @brief Копирует доступную CPU часть блока с парой вызовов синхронизации.
 * @param b Блок. @param buf Массив CPU. @param bytes Размер.
 * @param send Направление CPU к RVE. @return Успех.
 */
static bool transfer(Block &b, void *buf, unsigned bytes, bool send)
{
    const unsigned mode = send ? RK_MMZ_SYNC_RW : RK_MMZ_SYNC_READONLY;
    if (bytes > b.mem.u32Size || RK_MPI_MMZ_FlushCacheStart(b.handle, 0, bytes, mode)) return false;
    void *ptr = (void *)(uintptr_t)b.mem.u64VirAddr;
    if (send) std::memcpy(ptr, buf, bytes);
    else std::memcpy(buf, ptr, bytes);
    return !RK_MPI_MMZ_FlushCacheEnd(b.handle, 0, bytes, mode);
}

/** @brief Описывает яркость либо матрицу SAD без дополнения строки.
 * @param b Память. @param sums true для 16-битных сумм 8×8. @return Описание для RVE.
 */
static IVE_IMAGE_S plane(const Block &b, bool sums = false)
{
    IVE_IMAGE_S im{};
    im.enType = sums ? IVE_IMAGE_TYPE_U16C1 : IVE_IMAGE_TYPE_U8C1;
    im.u32Width = im.u32Height = im.au32Stride[0] = sums ? side / tile : side;
    im.au64PhyAddr[0] = b.mem.u64PhyAddr;
    im.au64VirAddr[0] = b.mem.u64VirAddr;
    return im;
}

/** @brief Ожидает завершения задания с ограничением числа запросов.
 * @param rc Код запуска. @param job Задание. @param name Название. @return Успех.
 */
static bool wait_job(int rc, IVE_HANDLE job, const char *name)
{
    bool done = false;
    for (int i = 0; !rc && !done && i < 1000; ++i) rc = RK_MPI_IVE_Query(job, &done, true);
    if (!rc && done) return true;
    std::fprintf(stderr, "ive_probe: %s failed rc=%#x done=%d\n", name, rc, done);
    return false;
}

/** @brief Считает SAD каждого окна либо на CPU, либо с одним запросом RVE.
 * @param hw Выбор RVE. @param out Массив сумм. @return Успех.
 */
static bool run_sad(bool hw, uint16_t *out)
{
    if (!hw) {
        std::memset(out, 0, blocks * sizeof(*out));
        for (int i = 0; i < pixels; ++i)
            out[(i / side / tile) * (side / tile) + (i % side / tile)] += std::abs(x[i] - y[i]);
        return true;
    }
    IVE_HANDLE job{};
    auto a = plane(first), b = plane(second), dst = plane(sad, true);
    IVE_SAD_CTRL_S ctrl{};
    ctrl.enMode = IVE_SAD_MODE_MB_8X8;
    ctrl.enOutMode = IVE_SAD_OUT_MODE_SAD;
    ctrl.enOutBits = IVE_SAD_OUT_16_BITS;
    int rc = RK_MPI_IVE_SAD(&job, &a, &b, &dst, nullptr, &ctrl, true);
    return wait_job(rc, job, "SAD") && transfer(sad, out, blocks * sizeof(*out), false);
}

/** @brief Считает три момента для нормализации корреляции.
 * @param hw Выбор RVE. @param out Суммы xy, xx, yy. @return Успех.
 */
static bool run_ncc(bool hw, IVE_NCC_DST_MEM_S &out)
{
    if (!hw) {
        // Все три суммы заведомо меньше 2^31 на этом поле.
        unsigned xx = 0, yy = 0, xy = 0;
        for (int i = 0; i < pixels; ++i) {
            xx += x[i] * x[i];
            yy += y[i] * y[i];
            xy += x[i] * y[i];
        }
        out.u64Numerator = xy;
        out.u64QuadSum1 = xx;
        out.u64QuadSum2 = yy;
        return true;
    }
    IVE_HANDLE job{};
    auto a = plane(first), b = plane(second);
    int rc = RK_MPI_IVE_NCC(&job, &a, &b, &ncc.mem, true);
    return wait_job(rc, job, "NCC") && transfer(ncc, &out, sizeof(out), false);
}

/** @brief Удаляет постоянную составляющую по одинаковым суммам яркостей для CPU и RVE.
 * @param m Моменты. @param sx,sy Суммы яркостей. @return ZNCC.
 */
static double zncc(const IVE_NCC_DST_MEM_S &m, double sx, double sy)
{
    const double xx = double(m.u64QuadSum1) - sx * sx / pixels;
    const double yy = double(m.u64QuadSum2) - sy * sy / pixels;
    return (double(m.u64Numerator) - sx * sy / pixels) / std::sqrt(xx * yy);
}

/** @brief Сопоставляет пики на пяти целочисленных позициях вокруг сдвига +1.
 * @return Совпадают все суммы и каждый метод восстанавливает истинный сдвиг.
 */
static bool correlation()
{
    int sad_pos[2]{}, ncc_pos[2]{}, sad_errors = 0, ncc_errors = 0;
    int best_sad[2] = {255 * pixels + 1, 255 * pixels + 1};
    double best_ncc[2] = {-2, -2};
    double t_sad[2][5 * repeat]{}, t_ncc[2][5 * repeat]{};
    unsigned seed = 42;
    for (auto &v : x) {
        seed = 1664525u * seed + 1013904223u;
        v = seed >> 24;
    }
    if (!transfer(first, x, pixels, true)) return false;
    for (int shift = -2; shift <= 2; ++shift) {
        int sx = 0, sy = 0;
        for (int i = 0; i < pixels; ++i) {
            int j = i / side * side + (i % side + side + shift - 1) % side;
            y[i] = x[j] / 2 + 40;
            sx += x[i];
            sy += y[i];
        }
        if (!transfer(second, y, pixels, true)) return false;
        for (int r = -1; r < repeat; ++r) {
            uint16_t sums[2][blocks]{};
            IVE_NCC_DST_MEM_S m[2]{};
            for (int hw = 0; hw < 2; ++hw) {
                const double start = now();
                if (!run_sad(hw, sums[hw])) return false;
                const double middle = now();
                if (!run_ncc(hw, m[hw])) return false;
                const double end = now();
                if (r >= 0) {
                    t_sad[hw][(shift + 2) * repeat + r] = middle - start;
                    t_ncc[hw][(shift + 2) * repeat + r] = end - middle;
                }
                int sum = 0;
                for (auto v : sums[hw]) sum += v;
                const double corr = zncc(m[hw], sx, sy);
                if (sum < best_sad[hw]) { best_sad[hw] = sum; sad_pos[hw] = shift; }
                if (corr > best_ncc[hw]) { best_ncc[hw] = corr; ncc_pos[hw] = shift; }
            }
            for (int k = 0; k < blocks; ++k) sad_errors += sums[0][k] != sums[1][k];
            ncc_errors += m[0].u64Numerator != m[1].u64Numerator ||
                          m[0].u64QuadSum1 != m[1].u64QuadSum1 || m[0].u64QuadSum2 != m[1].u64QuadSum2;
        }
    }
    for (int h = 0; h < 2; ++h) {
        std::sort(t_sad[h], t_sad[h] + 5 * repeat);
        std::sort(t_ncc[h], t_ncc[h] + 5 * repeat);
        std::printf("%s p50_us SAD=%.2f NCC=%.2f peak_SAD=%d peak_ZNCC=%d ZNCC=%.8f\n",
                    h ? "RVE" : "CPU", t_sad[h][5 * repeat / 2], t_ncc[h][5 * repeat / 2],
                    sad_pos[h], ncc_pos[h], best_ncc[h]);
    }
    std::printf("SAD block mismatches=%d NCC moment-set mismatches=%d\n", sad_errors, ncc_errors);
    return !sad_errors && !ncc_errors && sad_pos[0] == 1 && sad_pos[1] == 1 && ncc_pos[0] == 1 && ncc_pos[1] == 1;
}

/** @brief Выделяет локальные максимумы меньшего собственного числа градиентов 3×3.
 * @param out Перечень углов CPU. @return true, если углы найдены.
 */
static bool cpu_corners(IVE_ST_CORNER_INFO_S &out)
{
    static float score[pixels]; ///< Границы остаются нулевыми.
    for (int row = 2; row < side - 2; ++row) {
        for (int col = 2; col < side - 2; ++col) {
            int xx = 0, yy = 0, xy = 0;
            for (int j = -1; j <= 1; ++j) {
                for (int i = -1; i <= 1; ++i) {
                    int p = (row + j) * side + col + i;
                    int gx = x[p + 1] - x[p - 1], gy = x[p + side] - x[p - side];
                    xx += gx * gx;
                    yy += gy * gy;
                    xy += gx * gy;
                }
            }
            float d = xx - yy, e = 2 * xy;
            score[row * side + col] = .5f * (xx + yy - std::sqrt(d * d + e * e));
        }
    }
    out.u16CornerNum = 0;
    for (int k = 2 * side; k < pixels - 2 * side; ++k) {
        if (score[k] < 1) continue;
        bool keep = true;
        for (int j = -1; j <= 1; ++j) {
            for (int i = -1; i <= 1; ++i) {
                int p = k + j * side + i;
                if (score[p] > score[k] || (score[p] == score[k] && p < k)) keep = false;
            }
        }
        if (keep && out.u16CornerNum < IVE_ST_MAX_CORNER_NUM) {
            auto &pt = out.astCorner[out.u16CornerNum++];
            pt.u16X = k % side;
            pt.u16Y = k / side;
        }
    }
    return out.u16CornerNum > 0;
}

/** @brief Выполняет оба этапа аппаратного Shi–Tomasi.
 * @param out Перечень углов RVE. @return Успех.
 */
static bool hw_corners(IVE_ST_CORNER_INFO_S &out)
{
    IVE_HANDLE job{};
    auto a = plane(first);
    IVE_ST_CANDI_CORNER_CTRL_S cand{};
    cand.u0q8QualityLevel = 1;
    IVE_ST_CORNER_CTRL_S filter{};
    filter.stMem = scratch.mem;
    filter.u16MaxCornerNum = IVE_ST_MAX_CORNER_NUM;
    filter.u16MinDist = 2;
    int rc = RK_MPI_IVE_STCandiCorner(&job, &a, &candidates.mem, &cand, true);
    if (!wait_job(rc, job, "STCandiCorner")) return false;
    rc = RK_MPI_IVE_STCorner(&job, &a, &candidates.mem, &corners.mem, &filter, true);
    return wait_job(rc, job, "STCorner") && transfer(corners, &out, sizeof(out), false)
        && out.u16CornerNum <= IVE_ST_MAX_CORNER_NUM;
}

/** @brief Проверяет покрытие известных углов мишени с допуском два пикселя.
 * @param out Найденные точки. @return Количество различных верно найденных пересечений.
 */
static int matches(const IVE_ST_CORNER_INFO_S &out)
{
    int good = 0;
    for (int row = step; row < side; row += step) {
        for (int col = step; col < side; col += step) {
            for (int i = 0; i < out.u16CornerNum; ++i) {
                auto pt = out.astCorner[i];
                if (std::abs(pt.u16X - col) <= 2 && std::abs(pt.u16Y - row) <= 2) {
                    ++good;
                    break;
                }
            }
        }
    }
    return good;
}

/** @brief Сравнивает отклики на клетчатом поле без учёта загрузки изображения.
 * @return true при полном покрытии поля обоими детекторами во всех повторах.
 */
static bool corner_test()
{
    for (int k = 0; k < pixels; ++k)
        x[k] = ((k / side / step + k % side / step) & 1) ? 210 : 40;
    if (!transfer(first, x, pixels, true)) return false;
    bool ok = true;
    for (int hw = 0; hw < 2; ++hw) {
        double t[repeat]{};
        int worst = known;
        IVE_ST_CORNER_INFO_S out{};
        for (int i = -1; i < repeat; ++i) {
            const double start = now();
            if (!(hw ? hw_corners(out) : cpu_corners(out))) return false;
            if (i >= 0) t[i] = now() - start;
            worst = std::min(worst, matches(out));
        }
        std::sort(t, t + repeat);
        std::printf("%s Shi-Tomasi p50_us=%.2f corners=%u min_hits=%d/%d\n",
                    hw ? "RVE" : "CPU", t[repeat / 2], unsigned(out.u16CornerNum), worst, known);
        if (worst != known) ok = false;
    }
    return ok;
}
} // namespace

/** @brief Отдельный аппаратный тест. Ограничивает время и число запросов драйверу.
 * @return 0 при прохождении обеих проверок, 1 при ошибке.
 */
int main()
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    alarm(20);
    if (RK_MPI_SYS_Init()) return 1;
    const bool ready = !RK_MPI_IVE_Init();
    bool ok = ready && alloc(first, pixels) && alloc(second, pixels)
        && alloc(sad, blocks * sizeof(uint16_t)) && alloc(ncc, sizeof(IVE_NCC_DST_MEM_S))
        && alloc(candidates, 2 * pixels + sizeof(IVE_ST_CANDI_STACK_SIZE_S))
        && alloc(scratch, pixels + 2 * sizeof(IVE_ST_CORNER_MEM_S))
        && alloc(corners, sizeof(IVE_ST_CORNER_INFO_S));
    if (ok) {
        std::puts("ive_probe: 128x128, fixed inputs in CMA, driver + query + readback");
        const bool corr = correlation();
        const bool st = corner_test();
        ok = corr && st;
    } else {
        std::fprintf(stderr, "ive_probe: IVE/MMZ init failed\n");
    }
    if (ready && RK_MPI_IVE_Deinit()) ok = false;
    for (auto *b : {&first, &second, &sad, &ncc, &candidates, &scratch, &corners})
        if (b->handle && RK_MPI_MMZ_Free(b->handle)) ok = false;
    if (RK_MPI_SYS_Exit()) ok = false;
    alarm(0);
    return ok ? 0 : 1;
}
