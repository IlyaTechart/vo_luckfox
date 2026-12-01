/** @file test_m01_scale.c
 * @brief Проверка масштаба M01 на временной шкале кадров, без платы.
 */
#include "m01_scale.h"
#include <assert.h>
#include <math.h>

/** @brief Проверяет интерполяцию, выброс, ступень, потерю отражения и опоздавший ответ.
 * @return 0 при успешной проверке.
 */
int main(void)
{
    M01History h = {{{1,1000},{1.5,1100},{2,3000},{2.5,3010}},4};
    assert(fabs(m01_interval_scale(&h,1.1,1.4)-1.05)<1e-8);
    assert(isnan(m01_interval_scale(&h,1.45,1.55)));
    assert(isnan(m01_interval_scale(&h,1.6,1.9)));
    assert(fabs(m01_interval_scale(&h,2,2.5)-3.005)<1e-8);
    assert(isnan(m01_interval_scale(&h,2.49,2.51)));
    assert(isnan(m01_recent_scale(&h,4.1)));
    h.count=3;
    assert(isnan(m01_recent_scale(&h,2.1)));
    h.samples[2].mm=-1;
    assert(isnan(m01_interval_scale(&h,1.6,2)));
    h.samples[2]=(M01Reading){3.1,1100};
    assert(isnan(m01_interval_scale(&h,1.6,2)));
    h.samples[2]=(M01Reading){2,1000};
    assert(fabs(m01_recent_scale(&h,2)-1.010)<1e-8);
    assert(fabs(m01_interval_scale(&h,1.25,1.75)-1.07625)<1e-8);
    h.samples[2].session = 1;
    assert(isnan(m01_recent_scale(&h,2)));
    h.samples[3]=(M01Reading){2.1,1050,1,2};
    h.count=4;
    assert(fabs(m01_recent_scale(&h,2.1)-1.05)<1e-8);
    return 0;
}
