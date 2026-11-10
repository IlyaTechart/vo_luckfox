/**
 * @file feature_grid.cpp
 * @brief Реализация поиска точек по сетке.
 *
 * Как выбираются точки:
 *  1. Обрабатываются ТОЛЬКО ячейки, где не хватает точек (это дорого: на всём кадре ~35 мс).
 *     Ячейка уменьшается до размера копии 320×180, и для каждого её пикселя считается «сила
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
#include "feature_grid.h"

#define BASE_W       320    ///< ширина кадра, для которой заданы расстояния ниже
#define FILL_BORDER  16     ///< новые точки — не ближе к краю кадра (пикселей кадра 320×180)
#define MIN_DIST     6      ///< минимальное расстояние между точками (пикселей кадра 320×180)
#define SAT_LEVEL    230    ///< пиксель копии ярче этого — пересвет (блик, лампа, окно)
#define SAT_GROW     2      ///< и вокруг него на столько пикселей (кадра 320×180) точек не ставить
#define COOLDOWN     15     ///< сколько кадров не проверять ячейку, где углов не нашлось (0,5 с)
#define CELLS_PER_CALL 3    ///< сколько ячеек обрабатывать за кадр (кроме первого кадра) — без рывков

static int   cooldown[GRID_COLS * GRID_ROWS];  ///< сколько кадров ещё не проверять ячейку
static float ref_max = 0;                      ///< самая сильная сила угла, какая встречалась (медленно забывается)
static int   next_cell = 0;                    ///< с какой ячейки начинать обход в следующий раз (по кругу)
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
 * @param[out] lmax большее собственное число, CV_32F
 */
static void corner_eig(const cv::Mat &src, cv::Mat &lmin, cv::Mat &lmax)
{
    int h = src.rows, w = src.cols;
    lmin.create(h, w, CV_32F);
    lmax.create(h, w, CV_32F);
    lmin.setTo(0);
    lmax.setTo(0);
    if (h < 3 || w < 3) return;
    cv::Mat pad;
    cv::copyMakeBorder(src, pad, 1, 1, 1, 1, cv::BORDER_REFLECT_101);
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
    if (cell >= 0 && cell < GRID_COLS * GRID_ROWS) cooldown[cell] = COOLDOWN;
}

void features_reset(void)
{
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) cooldown[c] = 0;
}

int features_fill(const cv::Mat &gray, std::vector<cv::Point2f> &pts, const unsigned char *allow, int all)
{
    // Во сколько раз копия для поиска меньше кадра (целое): 6 для 1920 → 320, 3 для 1920 → 640.
    int f = (int)(gray.cols / (float)fp.detect_w + 0.5f);
    if (f < 1) f = 1;
    float ks = gray.cols / (float)f / BASE_W;           // пикселей копии на пиксель кадра 320×180
    int border = (int)(FILL_BORDER * ks + 0.5f), grow = std::max(1, (int)(SAT_GROW * ks + 0.5f));
    float min_dist = MIN_DIST * ks;

    // 1. Сколько точек уже есть в каждой ячейке.
    int count[GRID_COLS * GRID_ROWS] = { 0 };
    for (size_t i = 0; i < pts.size(); i++)
        count[features_cell(pts[i], gray.size())]++;
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++)
        if (cooldown[c] > 0) cooldown[c]--;

    // Уже имеющиеся точки — в координатах копии 320×180 (чтобы не ставить новые слишком близко).
    std::vector<cv::Point2f> taken;
    for (size_t i = 0; i < pts.size(); i++)
        taken.push_back(pts[i] * (1.0f / f));

    // 2. Обходим ячейки по кругу, начиная с next_cell; обрабатываем только те, где точек не хватает
    //    и которые не «отдыхают», и не больше CELLS_PER_CALL за кадр (на первом кадре — все),
    //    чтобы дорогой поиск размазывался по кадрам, а не случался рывками.
    std::vector<cv::Point2f> added;
    int sw = gray.cols / f, sh = gray.rows / f;             // размер копии
    int ncells = GRID_COLS * GRID_ROWS;
    int budget = pts.empty() || all ? ncells : CELLS_PER_CALL;
    for (int k = 0; k < ncells && budget > 0; k++) {
        {
            int c = (next_cell + k) % ncells;
            int cx = c % GRID_COLS, cy = c / GRID_COLS;
            int need = PER_CELL - count[c];
            if (need <= 0 || cooldown[c] > 0 || (allow && !allow[c])) continue;
            budget--;
            next_cell = (c + 1) % ncells;

            // Ячейка в координатах копии и полного кадра.
            cv::Rect sc(cx * sw / GRID_COLS, cy * sh / GRID_ROWS, sw / GRID_COLS, sh / GRID_ROWS);
            cv::Mat small, eig;
            if (f > 1) {
                cv::Rect fc(sc.x * f, sc.y * f, sc.width * f, sc.height * f);
                cv::resize(gray(fc), small, sc.size(), 0, 0, cv::INTER_AREA);  // блоки f×f → пиксель
            } else {
                small = gray(sc);
            }
            // Собственные числа λ1, λ2 матрицы градиентов в каждом пикселе: насколько сильно меняется
            // яркость в двух главных направлениях. Угол или пятно — оба большие; край (прямая
            // линия) — одно большое, другое почти 0: вдоль линии KLT не за что зацепиться.
            // Сила угла = меньшее из них.
            cv::Mat emax;
            corner_eig(small, eig, emax);
            // Пересвеченные места (и полоса вокруг них): край блика — очень контрастный «угол»,
            // но блик едет вместе с наклоном камеры, а не с поверхностью.
            cv::Mat sat = small >= SAT_LEVEL;
            cv::dilate(sat, sat, cv::Mat(), cv::Point(-1, -1), grow);
            // Порог: ниже из «доля от самого сильного угла кадра» и «доля от самого сильного угла
            // ячейки», но не ниже шума. В ячейке слабой текстуры (поле рядом с деревьями) берутся
            // её лучшие места, а не ничего.
            double vmax;
            cv::minMaxLoc(eig, NULL, &vmax);
            ref_max = std::max(ref_max * 0.99f, (float)vmax);
            float thr = std::max(std::min(ref_max * fp.quality, (float)vmax * fp.cell_quality), fp.min_eig);

            // Кандидаты: локальные максимумы (не меньше 4 соседей) выше порога, не у края кадра.
            std::vector<Cand> cand;
            for (int y = 1; y < eig.rows - 1; y++) {
                int gy = sc.y + y;
                if (gy < border || gy >= sh - border) continue;
                const float *r = eig.ptr<float>(y), *ru = eig.ptr<float>(y - 1), *rd = eig.ptr<float>(y + 1);
                const float *rmax = emax.ptr<float>(y);
                const unsigned char *rs = sat.ptr<unsigned char>(y);
                for (int x = 1; x < eig.cols - 1; x++) {
                    int gx = sc.x + x;
                    if (gx < border || gx >= sw - border) continue;
                    float v = r[x];
                    if (v > thr && v >= r[x - 1] && v >= r[x + 1] && v >= ru[x] && v >= rd[x] &&
                        v >= fp.edge_ratio * rmax[x] && !rs[x])
                        cand.push_back({ v, gx, gy });
                }
            }
            // Сильнейшие — первыми; берём, пока не набрали нужное число и есть место.
            std::sort(cand.begin(), cand.end(), [](const Cand &a, const Cand &b) { return a.v > b.v; });
            int got = 0;
            for (size_t i = 0; i < cand.size() && got < need; i++) {
                cv::Point2f p((float)cand[i].x, (float)cand[i].y);
                bool near = false;
                for (size_t j = 0; j < taken.size() && !near; j++) {
                    cv::Point2f d = taken[j] - p;
                    near = d.dot(d) < min_dist * min_dist;
                }
                if (near) continue;
                taken.push_back(p);
                added.push_back(p);
                got++;
            }
            // Ничего не нашлось (ровное место) — не проверять ячейку ближайшие COOLDOWN кадров.
            if (got == 0) cooldown[c] = COOLDOWN;
        }
    }
    if (added.empty()) return 0;

    // 4. Перевод в координаты полного кадра: пиксель (i, j) копии — это блок f×f с центром
    //    (i·f + (f−1)/2, ...). Потом уточнение по самому кадру с точностью до долей пикселя.
    if (f > 1) {
        std::vector<cv::Point2f> coarse(added.size());
        for (size_t i = 0; i < added.size(); i++) {
            coarse[i] = cv::Point2f(added[i].x * f + (f - 1) / 2.0f, added[i].y * f + (f - 1) / 2.0f);
            added[i] = coarse[i];
        }
        cv::cornerSubPix(gray, added, cv::Size(f, f), cv::Size(-1, -1),
                         cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 5, 0.05));
        // Если уточнение «уехало» дальше блока — угол на полном кадре не выделился, берём грубый.
        for (size_t i = 0; i < added.size(); i++) {
            cv::Point2f d = added[i] - coarse[i];
            if (d.dot(d) > (float)(2 * f * 2 * f)) added[i] = coarse[i];
        }
    }
    pts.insert(pts.end(), added.begin(), added.end());
    return (int)added.size();
}
