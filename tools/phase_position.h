/** @file phase_position.h
 * @brief Сглаживание отображаемых координат в vo_replay --phase-study both.
 * Кольцо хранит интеграл пути. Выход фильтра не возвращается в оценку шага.
 */
#pragma once
#include <algorithm>
#include <cmath>

/** @brief История одного непрерывного интервала повторного воспроизведения. */
struct PhasePosition {
    struct Fix {
        double t, x, y, noise; ///< Время экспозиции, координаты до стабилизации и вес шума.
    };
    static constexpr int capacity=32; ///< Запас на половину секунды при 25 кадрах/с.
    Fix ring[capacity]{}; ///< Последние положения без обратной связи.
    int head=0, count=0; ///< Индекс следующей записи и заполнение кольца.
    unsigned epoch=0; ///< Эпоха часов контроллера.
    double age=0; ///< Вклад задержки скользящего среднего, с.
};

/** @brief Усреднить траекторию за последние 480 мс с учётом реальных интервалов.
 * @param s История одного потока.
 * @param epoch Эпоха контроллера.
 * @param fix Текущее положение по интегралу движения.
 * @param[in,out] x,y На входе штатная оценка, на выходе координаты для графика, м.
 * @return Ничего. При сильной дрожи сохраняется штатная оценка на прямой. */
inline void phase_position_update(PhasePosition &s, unsigned epoch, PhasePosition::Fix fix,
                                  double &x, double &y)
{
    constexpr double window=0.48;
    constexpr int size=PhasePosition::capacity;
    s.age=0;
    if (!std::isfinite(fix.t+fix.x+fix.y+fix.noise)) {
        s.count=0;
        return;
    }
    const double dt=fix.t-s.ring[(s.head+size-1)%size].t;
    if (epoch!=s.epoch || dt<=0 || dt>window) s.count=0;
    s.epoch=epoch;
    s.ring[s.head]=fix;
    s.head=(s.head+1)%size;
    s.count=std::min(s.count+1,size);
    if (s.count<2) return;

    // Вес меняется плавно, чтобы отдельный всплеск гироскопа не сдвигал трек рывком.
    double noise=0, area_x=0, area_y=0, span=0;
    const int samples=std::min(s.count,25);
    for (int i=0;i<s.count;++i) {
        const auto &p=s.ring[(s.head+size-1-i)%size];
        if (i<samples) noise+=p.noise;
        if (i==0 || span>=window) continue;
        const auto &q=s.ring[(s.head+size-i)%size];
        // Обрезаем только часть отрезка до левой границы окна. Координата
        // здесь меняется линейно между двумя уже полученными измерениями.
        const double width=std::min(q.t-p.t,window-span);
        const double k=0.5*width/(q.t-p.t);
        area_x+=width*(q.x+k*(p.x-q.x));
        area_y+=width*(q.y+k*(p.y-q.y));
        span+=width;
    }
    const double weight=1.-noise/samples;
    x+=weight*(area_x/span-x);
    y+=weight*(area_y/span-y);
    s.age=weight*span*0.5;
}
