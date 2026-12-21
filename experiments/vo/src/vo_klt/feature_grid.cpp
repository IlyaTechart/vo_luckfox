/**
 * @file feature_grid.cpp
 * @brief Реализация поиска точек по сетке.
 *
 * Как выбираются точки:
 *  1. Обрабатываются ТОЛЬКО ячейки, где не хватает точек (это дорого: на всём кадре ~35 мс).
 *     При полном поиске кадр уменьшается один раз, при частичном — только нужные ячейки.
 *     В программном поиске для каждого пикселя ячейки считается «сила
 *     угла» — минимальное собственное число матрицы градиентов вокруг пикселя
 *     (как cv::cornerEigenValsAndVecs и goodFeaturesToTrack; свой быстрый расчёт — corner_eig). Угол — большое число, край
 *     линии и ровное место — маленькое. Дополнительно отбрасываются «края» (меньшее число меньше
 *     edge_ratio от большего) и места у пересвеченных пятен (ярче SAT_LEVEL — блик, лампа).
 *  2. Порог — ниже из двух: доля от самого сильного угла, какой встречался в кадре (quality), или
 *     доля от самого сильного угла самой ячейки (cell_quality), — но не ниже уровня шума (min_eig).
 *     Общий порог не даёт ставить точки на шум в ровной ячейке рядом с контрастными; порог по
 *     ячейке позволяет брать слабую, но настоящую текстуру (ровное поле), когда в кадре есть
 *     что-то очень контрастное (деревья, дорога), задирающее общий порог. Замер: текстура поля
 *     ~0,0002, шум σ = 1–2 ~0,00002, деревья ~0,05 (копия 320 px).
 *  3. В ячейке берутся самые сильные пиксели выше порога, не ближе MIN_DIST друг к другу и к
 *     уже имеющимся точкам. Если не нашлось ни одного — ячейка «отдыхает» COOLDOWN кадров.
 *  4. На полном кадре каждый найденный угол уточняется до долей пикселя (cv::cornerSubPix).
 *
 * Все расстояния заданы для кадра 320×180 и пересчитываются для копии, на которой идёт поиск
 * (её ширина — detect_w; по умолчанию 320, то есть ×1/6 от полного кадра 1920×1080).
 */
#include <math.h>
#include <algorithm>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>
#include "feature_grid.h"

#define BASE_W       320    ///< ширина кадра, для которой заданы расстояния ниже
#define FILL_BORDER  16     ///< новые точки — не ближе к краю кадра (пикселей кадра 320×180)
#define MIN_DIST     6      ///< минимальное расстояние между точками (пикселей кадра 320×180)
#define SAT_LEVEL    230    ///< пиксель копии ярче этого — пересвет (блик, лампа, окно)
#define SAT_GROW     2      ///< и вокруг него на столько пикселей (кадра 320×180) точек не ставить
#define COOLDOWN     15     ///< сколько кадров не проверять ячейку, где углов не нашлось (0,5 с)
#define CELLS_PER_CALL 3    ///< сколько ячеек обрабатывать за кадр (кроме первого кадра) — без рывков

/** @brief История обхода одной опоры. Пробный кадр получает собственную историю. */
struct GridHistory {
    int cooldown[GRID_COLS * GRID_ROWS] = {}; ///< Остаток паузы для каждой ячейки.
    float ref_max = 0; ///< Оценка силы лучшего угла.
    int next_cell = 0; ///< Начало следующего обхода.
};
static GridHistory reference_grid; ///< История пополнения рабочей опоры.
static FeatureParams fp = { 320, 0.02f, 0.1f, 0.0001f, 0.2f };   ///< настройки поиска (см. FeatureParams)

FeatureParams *features_params(void)
{
    return &fp;
}

int features_cell(cv::Point2f p, cv::Size size)
{
    int cx = (int)(p.x * GRID_COLS / size.width);
    int cy = (int)(p.y * GRID_ROWS / size.height);
    cx = cx < 0 ? 0 : (cx >= GRID_COLS ? GRID_COLS - 1 : cx);
    cy = cy < 0 ? 0 : (cy >= GRID_ROWS ? GRID_ROWS - 1 : cy);
    return cy * GRID_COLS + cx;
}

/**
 * @brief Кандидат в точки: сила угла и положение на копии кадра.
 */
struct Cand {
    float v;    ///< сила угла
    int   x, y; ///< положение, пикселей копии
};

/**
 * @brief «Сила угла» в каждом пикселе: меньшее и большее собственные числа матрицы градиентов.
 *
 * То же, что cv::cornerEigenValsAndVecs(src, 3, 3) (Собель 3×3, сумма по окну 3×3, тот же масштаб
 * 1/(4·3·255) — поэтому пороги min_eig и др. не меняют смысла), но в несколько раз быстрее на плате:
 * считаем в целых числах и только два нужных числа, без собственных векторов.
 *  - градиенты Ix, Iy — Собель по картинке с отражённым краем (как BORDER_REFLECT_101 в OpenCV);
 *  - в окне 3×3 суммы A = ΣIx², B = ΣIx·Iy, C = ΣIy²;
 *  - собственные числа матрицы [[A, B], [B, C]]: (A+C)/2 ± √(((A−C)/2)² + B²).
 * Крайние строки и столбцы — 0 (окно 3×3 вылезло бы за ячейку; точки там всё равно не ставятся).
 * @param src     ячейка копии кадра, CV_8UC1
 * @param[out] lmin меньшее собственное число (сила угла), CV_32F того же размера
 * @param[in] isolated Отражать границу ячейки независимо от соседних ячеек общей копии.
 * @param[out] lmax большее собственное число, CV_32F
 */
static void corner_eig(const cv::Mat &src, cv::Mat &lmin, cv::Mat &lmax, bool isolated)
{
    int h = src.rows, w = src.cols;
    lmin.create(h, w, CV_32F);
    lmax.create(h, w, CV_32F);
    lmin.setTo(0);
    lmax.setTo(0);
    if (h < 3 || w < 3) return;
    cv::Mat pad;
    cv::copyMakeBorder(src, pad, 1, 1, 1, 1, cv::BORDER_REFLECT_101 | (isolated ? cv::BORDER_ISOLATED : 0));
    // Произведения градиентов в каждом пикселе (целые: |Ix|, |Iy| ≤ 4·255, сумма 9 штук влезает в int).
    std::vector<int> A(h * w), B(h * w), C(h * w);
    for (int y = 0; y < h; y++) {
        const unsigned char *r0 = pad.ptr<unsigned char>(y), *r1 = pad.ptr<unsigned char>(y + 1),
                            *r2 = pad.ptr<unsigned char>(y + 2);
        int *a = &A[y * w], *b = &B[y * w], *c = &C[y * w];
        for (int x = 0; x < w; x++) {
            int dx = (r0[x + 2] - r0[x]) + 2 * (r1[x + 2] - r1[x]) + (r2[x + 2] - r2[x]);
            int dy = (r2[x] + 2 * r2[x + 1] + r2[x + 2]) - (r0[x] + 2 * r0[x + 1] + r0[x + 2]);
            a[x] = dx * dx;
            b[x] = dx * dy;
            c[x] = dy * dy;
        }
    }
    const float s = 1.0f / (4 * 3 * 255), s2 = s * s;      // масштаб OpenCV: Собель ×1/4, окно 3, 8 бит ×1/255
    for (int y = 1; y < h - 1; y++) {
        float *lo = lmin.ptr<float>(y), *hi = lmax.ptr<float>(y);
        for (int x = 1; x < w - 1; x++) {
            int sa = 0, sb = 0, sc = 0;
            for (int k = -1; k <= 1; k++) {
                int i = (y + k) * w + x;
                sa += A[i - 1] + A[i] + A[i + 1];
                sb += B[i - 1] + B[i] + B[i + 1];
                sc += C[i - 1] + C[i] + C[i + 1];
            }
            float fa = sa * s2, fb = sb * s2, fc = sc * s2;
            float t = (fa + fc) * 0.5f, d = sqrtf((fa - fc) * (fa - fc) * 0.25f + fb * fb);
            lo[x] = t - d;
            hi[x] = t + d;
        }
    }
}

void features_rest(int cell)
{
    if (cell >= 0 && cell < GRID_COLS * GRID_ROWS) reference_grid.cooldown[cell] = COOLDOWN;
}

void features_reset(void)
{
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) reference_grid.cooldown[c] = 0;
}

/** @brief Размеры поиска на уменьшенной копии кадра. */
struct GridGeometry {
    int factor;           ///< Число пикселей полного кадра на пиксель копии по каждой оси.
    cv::Size size;        ///< Размер копии в пикселях.
    cv::Rect interior;    ///< Область копии, в которой разрешено ставить точки.
    int saturation_grow;  ///< Число итераций расширения маски пересвета.
    float min_distance;   ///< Минимальное расстояние между точками на копии, пиксели.
};

/** @brief Пересчитывает размеры и отступы детектора под заданную ширину поиска.
 * @param[in] frame_size Размер исходного кадра.
 * @param[in] detect_width Желаемая ширина копии в пикселях.
 * @return Геометрия сетки с целочисленным коэффициентом уменьшения.
 */
static GridGeometry grid_geometry(cv::Size frame_size, int detect_width)
{
    const int factor = std::max(1, (int)(frame_size.width / (float)detect_width + 0.5f));
    const float scale = frame_size.width / (float)factor / BASE_W;
    const cv::Size size(frame_size.width / factor, frame_size.height / factor);
    const int border = (int)(FILL_BORDER * scale + 0.5f);
    return {factor, size, cv::Rect(border, border, size.width - 2 * border, size.height - 2 * border),
            std::max(1, (int)(SAT_GROW * scale + 0.5f)), MIN_DIST * scale};
}

/** @brief Готовит изображение одной ячейки в разрешении детектора.
 * @param[in] gray Полный кадр яркости.
 * @param[in] cell Прямоугольник ячейки в координатах копии.
 * @param[in] factor Коэффициент уменьшения.
 * @return Уменьшенная ячейка либо область исходного изображения при масштабе 1:1.
 */
static cv::Mat cell_image(const cv::Mat &gray, cv::Rect cell, int factor)
{
    if (factor == 1) return gray(cell);
    cv::Rect source(cell.x * factor, cell.y * factor, cell.width * factor, cell.height * factor);
    cv::Mat small;
    cv::resize(gray(source), small, cell.size(), 0, 0, cv::INTER_AREA);
    return small;
}

/** @brief Формирует запретную область вокруг засвеченных пикселей.
 * @param[in] small Яркость в разрешении поиска. @param[in] grow Радиус расширения.
 * @return Пустая матрица, если засветки нет.
 */
static cv::Mat saturation_mask(const cv::Mat &small, int grow)
{
    double peak;
    cv::minMaxLoc(small, nullptr, &peak);
    if (peak < SAT_LEVEL) return {};
    cv::Mat mask = small >= SAT_LEVEL;
    cv::dilate(mask, mask, cv::Mat(), cv::Point(-1,-1), grow);
    return mask;
}

/** @brief Находит локальные максимумы силы угла в ячейке и отсеивает края и пересвет.
 * @param[in] small Ячейка в разрешении детектора.
 * @param[in] origin Левый верхний угол ячейки в координатах копии.
 * @param[in] geometry Размеры поиска и отступов.
 * @param[in,out] ref_max Оценка максимальной силы угла на опоре, обновляется для каждой ячейки.
 * @return Кандидаты в координатах копии в порядке обхода строк.
 */
static std::vector<Cand> cell_candidates(const cv::Mat &small, cv::Point origin,
                                         const GridGeometry &geometry, float &ref_max)
{
    cv::Mat eig, emax;
    corner_eig(small, eig, emax, geometry.factor > 1);
    cv::Mat saturated = saturation_mask(small, geometry.saturation_grow);

    double cell_max;
    cv::minMaxLoc(eig, NULL, &cell_max);
    ref_max = std::max(ref_max * 0.99f, (float)cell_max);
    const float threshold = std::max(std::min(ref_max * fp.quality, (float)cell_max * fp.cell_quality), fp.min_eig);

    std::vector<Cand> candidates;
    for (int y = 1; y < eig.rows - 1; y++) {
        int gy = origin.y + y;
        if (gy < geometry.interior.y || gy >= geometry.interior.y + geometry.interior.height) continue;
        const float *row = eig.ptr<float>(y), *above = eig.ptr<float>(y - 1), *below = eig.ptr<float>(y + 1);
        const float *largest = emax.ptr<float>(y);
        const unsigned char *mask = saturated.empty() ? nullptr : saturated.ptr<unsigned char>(y);
        for (int x = 1; x < eig.cols - 1; x++) {
            int gx = origin.x + x;
            if (gx < geometry.interior.x || gx >= geometry.interior.x + geometry.interior.width) continue;
            float v = row[x];
            if (v > threshold && v >= row[x - 1] && v >= row[x + 1] && v >= above[x] && v >= below[x] &&
                v >= fp.edge_ratio * largest[x] && (!mask || !mask[x]))
                candidates.push_back({v, gx, gy});
        }
    }
    return candidates;
}

/** @brief Добавляет сильнейшие углы ячейки с учётом расстояния до всех уже занятых точек.
 * @param[in,out] candidates Кандидаты ячейки, сортируются по убыванию силы.
 * @param[in] limit Сколько новых точек допускается в ячейке.
 * @param[in] min_distance Минимальное расстояние в пикселях копии.
 * @param[in,out] taken Координаты занятых точек на копии, новые дописываются в конец.
 * @return Число принятых точек.
 */
static int select_cell_points(std::vector<Cand> &candidates, int limit, float min_distance,
                              std::vector<cv::Point2f> &taken)
{
    std::sort(candidates.begin(), candidates.end(), [](const Cand &a, const Cand &b) { return a.v > b.v; });
    int added = 0;
    for (const Cand &candidate : candidates) {
        cv::Point2f point((float)candidate.x, (float)candidate.y);
        bool near = std::any_of(taken.begin(), taken.end(), [&](cv::Point2f occupied) {
            cv::Point2f delta = occupied - point;
            return delta.dot(delta) < min_distance * min_distance;
        });
        if (near) continue;
        taken.push_back(point);
        if (++added == limit) break;
    }
    return added;
}

/** @brief Переносит новые точки на полный кадр и уточняет координаты до долей пикселя.
 * @param[in] gray Исходный кадр яркости.
 * @param[in] factor Коэффициент уменьшения изображения при поиске.
 * @param[in,out] points На входе координаты на копии, на выходе координаты на полном кадре.
 */
static void refine_points(const cv::Mat &gray, int factor, std::vector<cv::Point2f> &points)
{
    if (factor == 1 || points.empty()) return;
    const float offset = (factor - 1) / 2.0f;
    for (cv::Point2f &p : points)
        p = cv::Point2f(p.x * factor + offset, p.y * factor + offset);
    const std::vector<cv::Point2f> coarse = points;
    cv::cornerSubPix(gray, points, cv::Size(factor, factor), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 5, 0.05));
    // При слишком большом смещении надёжнее оставить центр исходного блока.
    for (size_t i = 0; i < points.size(); i++) {
        cv::Point2f delta = points[i] - coarse[i];
        if (delta.dot(delta) > (float)(2 * factor * 2 * factor)) points[i] = coarse[i];
    }
}

/** @brief Пополняет опору из доступных ячеек, продолжая обход с предыдущей позиции.
 * @param[in] gray Кадр яркости.
 * @param[in,out] pts Координаты в пикселях полного кадра.
 * @param[in] allow Маска доступных ячеек или NULL для всех.
 * @param[in] all Полный обход при ненулевом значении.
 * @param[in,out] grid История только той опоры, на которой ищутся точки.
 * @param[in] min_points Минимальное число кандидатов перед уточнением.
 * @param[in] reduced Готовая уменьшенная яркость или пустая матрица.
 * @return Число добавленных точек.
 */
static int fill_grid(const cv::Mat &gray, std::vector<cv::Point2f> &pts, const unsigned char *allow, int all, GridHistory &grid, size_t min_points = 0,
                     cv::Mat reduced = {})
{
    const GridGeometry geometry = grid_geometry(gray.size(), fp.detect_w);
    const int cells = GRID_COLS * GRID_ROWS;
    int count[cells] = {};
    std::vector<cv::Point2f> taken;
    for (cv::Point2f point : pts) {
        ++count[features_cell(point, gray.size())];
        taken.push_back(point * (1.0f / geometry.factor));
    }
    for (int &remaining : grid.cooldown)
        if (remaining > 0) --remaining;

    int budget = pts.empty() || all ? cells : CELLS_PER_CALL;
    const bool whole_frame = budget == cells && geometry.factor > 1;
    const int start = grid.next_cell;
    for (int k = 0; k < cells && budget > 0; k++) {
        const int c = (start + k) % cells;
        const int need = PER_CELL - count[c];
        if (need <= 0 || grid.cooldown[c] > 0 || (allow && !allow[c])) continue;
        --budget;
        grid.next_cell = (c + 1) % cells;

        cv::Rect cell((c % GRID_COLS) * geometry.size.width / GRID_COLS,
                      (c / GRID_COLS) * geometry.size.height / GRID_ROWS,
                      geometry.size.width / GRID_COLS, geometry.size.height / GRID_ROWS);
        if (whole_frame && reduced.empty())
            reduced = cell_image(gray, cv::Rect(cv::Point(), geometry.size), geometry.factor);
        cv::Mat small = reduced.empty() ? cell_image(gray, cell, geometry.factor) : reduced(cell);
        auto candidates = cell_candidates(small, cell.tl(), geometry, grid.ref_max);
        if (select_cell_points(candidates, need, geometry.min_distance, taken) == 0)
            grid.cooldown[c] = COOLDOWN;
    }

    if (taken.size() < min_points) return 0;
    std::vector<cv::Point2f> added(taken.begin() + pts.size(), taken.end());
    refine_points(gray, geometry.factor, added);
    pts.insert(pts.end(), added.begin(), added.end());
    return (int)added.size();
}

int features_fill(const cv::Mat &gray, std::vector<cv::Point2f> &pts, const unsigned char *allow, int all)
{
    return fill_grid(gray, pts, allow, all, reference_grid);
}

cv::Size features_copy_size(cv::Size size)
{
    return grid_geometry(size, fp.detect_w).size;
}

void features_candidates(const cv::Mat &gray, std::vector<cv::Point2f> &pts, size_t min_points, const cv::Mat &reduced)
{
    GridHistory candidate_grid;
    pts.clear();
    fill_grid(gray, pts, NULL, 1, candidate_grid, min_points, reduced);
}


/** @brief Проверяет силу и форму угла в координатах, предложенных IVE.
 * @param[in] small Копия яркости. @param[in] p Центр с отступом минимум два пикселя.
 * @return Меньшее собственное число в масштабе corner_eig или ноль для края.
 */
static float seed_strength(const cv::Mat &small, cv::Point p)
{
    int a = 0, b = 0, c = 0;
    for (int y = p.y - 1; y <= p.y + 1; ++y) {
        const auto *top = small.ptr<uchar>(y-1), *mid = small.ptr<uchar>(y), *bot = small.ptr<uchar>(y+1);
        for (int x = p.x - 1; x <= p.x + 1; ++x) {
            int dx = top[x+1]-top[x-1] + 2*(mid[x+1]-mid[x-1]) + bot[x+1]-bot[x-1];
            int dy = bot[x-1]-top[x-1] + 2*(bot[x]-top[x]) + bot[x+1]-top[x+1];
            a += dx*dx;
            b += dx*dy;
            c += dy*dy;
        }
    }
    const float half = (a+c)*0.5f, diff = (a-c)*0.5f;
    const float radius = sqrtf(diff*diff + (float)b*b);
    if (half-radius < fp.edge_ratio*(half+radius)) return 0;
    return (half-radius) / (12.0f*255*12*255);
}

/** @brief Проверяет предложенные углы и пополняет только свободные места сетки.
 * @param[in] small Копия яркости. @param[in] g Геометрия детектора.
 * @param[in] saturated Запретная маска пересвета либо пустая матрица.
 * @param[in] seeds Кандидаты RVE или FAST в координатах копии.
 * @param[in,out] points Уже занятые и вновь принятые координаты копии.
 */
static void accept_seeds(const cv::Mat &small, const GridGeometry &g, const cv::Mat &saturated,
                         const std::vector<cv::Point> &seeds, std::vector<cv::Point2f> &points)
{
    const cv::Rect interior = g.interior & cv::Rect(2, 2, small.cols - 4, small.rows - 4);
    int counts[GRID_COLS * GRID_ROWS] = {};
    for (auto p : points) ++counts[features_cell(p, small.size())];
    std::vector<Cand> candidates[GRID_COLS * GRID_ROWS];
    float global_peak = 0;
    for (cv::Point p : seeds) {
        if (!interior.contains(p) || (!saturated.empty() && saturated.at<uchar>(p))) continue;
        const int c = features_cell(p, small.size());
        if (counts[c] >= PER_CELL) continue;
        const float strength = seed_strength(small, p);
        if (strength <= fp.min_eig) continue;
        candidates[c].push_back({strength, p.x, p.y});
        global_peak = std::max(global_peak, strength);
    }
    for (int c = 0; c < GRID_COLS * GRID_ROWS; ++c) {
        auto &cell = candidates[c];
        if (cell.empty()) continue;
        float peak = 0;
        for (const Cand &candidate : cell) peak = std::max(peak, candidate.v);
        const float threshold = std::min(global_peak * fp.quality, peak * fp.cell_quality);
        cell.erase(std::remove_if(cell.begin(), cell.end(),
                   [threshold](Cand candidate) { return candidate.v <= threshold; }), cell.end());
        select_cell_points(cell, PER_CELL - counts[c], g.min_distance, points);
    }
}

void features_from_seeds(const cv::Mat &gray, const cv::Mat &small, const std::vector<cv::Point> &seeds,
                         size_t min_points, size_t target_points, std::vector<cv::Point2f> &points)
{
    points.clear();
    double low, high;
    cv::minMaxLoc(small, &low, &high);
    // При разбросе R обе диагонали матрицы Собеля 3×3 не превышают (R/255)².
    if ((high-low)*(high-low) <= fp.min_eig*255*255 || low >= SAT_LEVEL) return;
    const GridGeometry g = grid_geometry(gray.size(), fp.detect_w);
    const cv::Mat saturated = high >= SAT_LEVEL ? saturation_mask(small, g.saturation_grow) : cv::Mat();
    accept_seeds(small, g, saturated, seeds, points);
    if (points.size() < target_points) {
        std::vector<cv::KeyPoint> corners;
        cv::FAST(small, corners, 5, true);
        std::vector<cv::Point> extra;
        extra.reserve(corners.size());
        for (const auto &corner : corners) extra.emplace_back(corner.pt);
        accept_seeds(small, g, saturated, extra, points);
    }
    if (points.size() < min_points) points.clear();
    else refine_points(gray, g.factor, points);
}
