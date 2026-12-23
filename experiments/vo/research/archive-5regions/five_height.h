/** @file five_height.h
 * @brief Прогноз относительного расширения по уже подтверждённым высотам JC02 в ПК-стенде.
 */
#pragma once
#include <cmath>
#include <cstdint>

/** @brief История только завершённых метрических шагов. */
struct FiveHeight {
    double t[11]={}; ///< Время каждой экспозиции, с.
    double h[11]={}; ///< Подтверждённая вертикальная высота, м.
    uint64_t session=0; ///< Номер сеанса дальномера.
    int count=0; ///< Доступные элементы с начала массивов.
};

/** @brief Добавить готовый шаг или сбросить окно на разрыве и переключении датчика.
 * @param v Короткая история. @param id Сеанс лазера. @param t Время измерения.
 * @param h Высота JC02 или NaN при отсутствии достоверного лазера.
 */
inline void five_push(FiveHeight &v,uint64_t id,double t,double h)
{
    if (!(std::isfinite(t) && std::isfinite(h) && h>=2)) {
        v.count=0;
        return;
    }
    if (v.count && (id!=v.session || t<=v.t[v.count-1] || t-v.t[v.count-1]>.06))
        v.count=0;
    v.session=id;
    if (v.count==11) {
        for (int i=1;i<11;i++) {
            v.t[i-1]=v.t[i];
            v.h[i-1]=v.h[i];
        }
        v.count--;
    }
    v.t[v.count]=t;
    v.h[v.count++]=h;
}

/** @brief Оценить H1/H2 − 1 на очередной паре без заглядывания вперёд.
 * @param v Только ранее выданные решения. @param now Время текущего кадра.
 * @param dt Реальный интервал между соседними экспозициями.
 * @return Относительное расширение или NaN при разрыве и устаревших данных.
 */
inline double five_forecast(const FiveHeight &v,double now,double dt)
{
    if (v.count<8 || !(dt>0 && dt<=.06) || !(now>v.t[v.count-1] && now-v.t[v.count-1]<=.2))
        return NAN;
    double x=0,y=0,xx=0,xy=0;
    for (int i=0;i<v.count;i++) {
        const double a=v.t[i]-now;
        x+=a;
        y+=v.h[i];
        xx+=a*a;
        xy+=a*v.h[i];
    }
    const double spread=xx-x*x/v.count;
    if (spread<1e-6) return NAN;
    const double rate=(xy-x*y/v.count)/spread;
    const double height=(y-rate*x)/v.count;
    return height>=2 ? -dt*rate/height : NAN;
}
