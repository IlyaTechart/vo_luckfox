/** @file height_test.cpp
 * @brief Проверка прогноза расширения без будущих отсчётов. Запуск ctest -R five_height.
 */
#include "../src/vo_phase/five_height.h"

/** @brief Проверить линейный подъём и снижение, пропуски, задержки и смену сеанса.
 * @return Ноль при корректных ответах. */
int main()
{
    FiveHeight v;
    for (int rate=-1;rate<=1;rate++) {
        v={};
        for (int i=0;i<=20;i++) {
            const double t=100+.04*i;
            five_push(v,1,t,40+rate*(t-100));
            if (i<7 && std::isfinite(five_forecast(v,t+.04,.04))) return 1;
        }
        const double scale=five_forecast(v,100.84,.04);
        if (!(std::abs(scale+.04*rate/(40+.84*rate))<1e-10)) return 2;
        if (std::isfinite(five_forecast(v,100.79,.04)) ||
            std::isfinite(five_forecast(v,100.84,.08)) ||
            std::isfinite(five_forecast(v,101.1,.04))) return 3;
    }
    five_push(v,2,100.84,40);
    if (v.count!=1) return 4;
    five_push(v,2,101.0,40);
    if (v.count!=1) return 5;
    five_push(v,2,101.04,NAN);
    return v.count ? 6 : 0;
}
