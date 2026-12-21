/**
 * @file motion.cpp
 * @brief Реализация RANSAC и доводки для модели «поворот + сдвиг».
 *
 * Почему 2 точки: у модели 3 неизвестных (θ, dx, dy), а одна пара точек даёт 2 уравнения.
 * Двух пар (4 уравнения) хватает с запасом: угол берём из направления отрезка между точками,
 * а сдвиг — из совпадения первой точки.
 */
#include <math.h>
#include "motion.h"

#define MAX_ITERS   60      ///< максимум попыток RANSAC
#define MIN_SPAN    0.1f    ///< 2 точки гипотезы — не ближе этой доли ширины кадра друг к другу

/**
 * @brief Повернуть вектор на угол (заданный косинусом и синусом).
 */
static inline cv::Point2f rot(cv::Point2f v, float cs, float sn)
{
    return cv::Point2f(cs * v.x - sn * v.y, sn * v.x + cs * v.y);
}

/**
 * @brief Ошибки всех точек для модели и оценка MSAC.
 *
 * Оценка MSAC = Σ max(0, thr² − e²): близкие к модели точки дают много, далёкие — ноль.
 * Это лучше простого подсчёта согласных точек: из двух моделей с одинаковым числом
 * согласных выигрывает та, к которой точки ближе.
 * @return оценка модели (чем больше, тем лучше)
 */
static float score_model(const std::vector<cv::Point2f> &p, const std::vector<cv::Point2f> &q,
                         cv::Point2f c, float theta, cv::Point2f t, float thr,
                         std::vector<unsigned char> *inl, int *n_inl, float *rms)
{
    float cs = cosf(theta), sn = sinf(theta), thr2 = thr * thr, score = 0, sum2 = 0;
    int n = 0;
    for (size_t i = 0; i < p.size(); i++) {
        cv::Point2f e = rot(p[i] - c, cs, sn) + t - (q[i] - c);
        float e2 = e.dot(e);
        int ok = e2 < thr2;
        if (ok) { score += thr2 - e2; sum2 += e2; n++; }
        if (inl) (*inl)[i] = (unsigned char)ok;
    }
    if (n_inl) *n_inl = n;
    if (rms) *rms = n ? sqrtf(sum2 / n) : 0;
    return score;
}

int motion_ransac(const std::vector<cv::Point2f> &p, const std::vector<cv::Point2f> &q,
                  cv::Point2f center, float thr, Motion &m, std::vector<unsigned char> &inl)
{
    int n = (int)p.size();
    inl.assign(n, 0);
    if (n < 2) return -1;

    // ---- 1. RANSAC ----
    static cv::RNG rng(12345);          // постоянное зерно: одинаковые данные — одинаковый результат
    float min_span = MIN_SPAN * 2 * center.x;   // 2·center.x — ширина кадра
    float best_score = -1, best_theta = 0;
    cv::Point2f best_t(0, 0);
    int iters = MAX_ITERS;
    for (int it = 0; it < iters; it++) {
        int a = rng.uniform(0, n), b = rng.uniform(0, n);
        cv::Point2f dp = p[b] - p[a];
        if (a == b || dp.dot(dp) < min_span * min_span) continue;   // слишком близко — угол неточен
        cv::Point2f dq = q[b] - q[a];
        // Угол: насколько повернулся отрезок между двумя точками.
        float theta = atan2f(dq.y, dq.x) - atan2f(dp.y, dp.x);
        theta = atan2f(sinf(theta), cosf(theta));                   // привести к −π..π
        // Сдвиг: чтобы первая точка совпала.
        cv::Point2f t = (q[a] - center) - rot(p[a] - center, cosf(theta), sinf(theta));

        int n_inl;
        float s = score_model(p, q, center, theta, t, thr, NULL, &n_inl, NULL);
        if (s > best_score) {
            best_score = s;
            best_theta = theta;
            best_t = t;
            // Сколько попыток нужно, чтобы с вероятностью 99 % хоть раз взять 2 хороших точки:
            // N = ln(1 − 0,99) / ln(1 − w²), где w — доля согласных точек.
            float w = (float)n_inl / n;
            if (w > 0.99f) w = 0.99f;
            int need = (int)(logf(0.01f) / logf(1 - w * w)) + 1;
            if (need < iters) iters = need > 8 ? need : 8;
        }
    }
    if (best_score < 0) return -1;      // не нашлось ни одной пары разнесённых точек

    // ---- 2. Доводка по всем согласным точкам (наименьшие квадраты, точная формула) ----
    // Для согласных точек ищем θ и t, при которых сумма квадратов ошибок минимальна:
    //   A, B — центры масс точек на прошлом и новом кадре (относительно центра кадра);
    //   θ = atan2( Σ (p−A)×(q−B), Σ (p−A)·(q−B) )   — «×» векторное, «·» скалярное произведение;
    //   t = B − R(θ)·A.
    float theta = best_theta;
    cv::Point2f t = best_t;
    for (int pass = 0; pass < 2; pass++) {
        score_model(p, q, center, theta, t, thr, &inl, NULL, NULL);
        cv::Point2f A(0, 0), B(0, 0);
        int k = 0;
        for (int i = 0; i < n; i++)
            if (inl[i]) { A += p[i] - center; B += q[i] - center; k++; }
        if (k < 2) break;
        A *= 1.0f / k;
        B *= 1.0f / k;
        float sc = 0, ss = 0;
        for (int i = 0; i < n; i++) {
            if (!inl[i]) continue;
            cv::Point2f a = p[i] - center - A, b = q[i] - center - B;
            ss += a.x * b.y - a.y * b.x;    // векторное произведение
            sc += a.x * b.x + a.y * b.y;    // скалярное произведение
        }
        theta = atan2f(ss, sc);
        t = B - rot(A, cosf(theta), sinf(theta));
    }

    score_model(p, q, center, theta, t, thr, &inl, &m.inliers, &m.rms);
    m.dx = t.x;
    m.dy = t.y;
    m.theta = theta;
    return 0;
}
