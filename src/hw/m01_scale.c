/** @file m01_scale.c
 * @brief Проверка согласованности последовательных измерений дальности.
 */
#include "m01_scale.h"
#include <math.h>

/** @brief Проверяет две стороны интервала, на котором разрешён метрический масштаб.
 * @param[in] a Предыдущий ответ. @param[in] b Следующий ответ.
 * @return 1 при допустимом интервале и изменении дальности.
 */
static int compatible(M01Reading a, M01Reading b)
{
    return a.mm > 0 && b.mm > 0 && b.t > a.t && b.t - a.t <= M01_MAX_GAP_S &&
           fabs((double)b.mm - a.mm) <= fmax(150.0, 0.10 * fmin(a.mm, b.mm));
}

double m01_recent_scale(const M01History *h, double t)
{
    if (h->count < 2) return NAN;
    M01Reading a = h->samples[h->count - 2], b = h->samples[h->count - 1];
    if (t < b.t || t - b.t > M01_MAX_GAP_S || !compatible(a, b)) return NAN;
    return b.mm * 0.001;
}

double m01_interval_scale(const M01History *h, double begin, double end)
{
    if (h->count < 2 || !(end > begin) || begin < h->samples[0].t ||
        end > h->samples[h->count - 1].t) return NAN;
    double area = 0;
    for (size_t i = 1; i < h->count; ++i) {
        M01Reading a = h->samples[i - 1], b = h->samples[i];
        double left = fmax(begin, a.t), right = fmin(end, b.t);
        if (right <= left) continue;
        if (!compatible(a, b)) return NAN;
        double weight = ((left - a.t) + (right - a.t)) / (2 * (b.t - a.t));
        area += (a.mm + weight * (b.mm - a.mm)) * (right - left);
    }
    return 0.001 * area / (end - begin);
}
