/** @file phase_heading.h
 * @brief Поправка направления метрического шага орто-ФК по гироскопу и ATTITUDE.
 * Вызывать phase_heading_update один раз на экспозицию в порядке съёмки.
 */
#pragma once
#include <cmath>

/** @brief Измерение в осях корпуса FRD. */
struct PhaseGyro {
    double t; ///< Время в шкале экспозиции, с.
    double y, z; ///< Угловые скорости вокруг правой и нижней осей, рад/с.
};

/** @brief Состояние интеграла и опорной позы одного потока экспозиций. */
struct PhaseHeading {
    struct Pose {
        double t, roll, pitch, yaw; ///< Более ранняя поза в той же эпохе.
    } past[4]{}; ///< История для запоздавшего гироскопа при 25 кадрах/с.
    int poses = 0; ///< Число заполненных элементов past.
    double matched = NAN; ///< Время последней совместной оценки ATT и гироскопа.
    unsigned epoch = 0; ///< Эпоха синхронизации.
    double t = NAN, roll = 0, pitch = 0, yaw = 0; ///< Предыдущая экспозиция, с, и углы, рад.
    double sample_t = NAN, rate = 0; ///< Последний отсчёт, с, и скорость курса, рад/с.
    double rate_energy = 0; ///< Сглаженный квадрат разности скоростей курса, (рад/с)².
    double gain = 1; ///< Текущий множитель угловой скорости при интегрировании.
    double integral = 0; ///< Изменение курса до последнего отсчёта, рад.
    double anchor = NAN; ///< Начальная разность ATT и интеграла с учётом прежней поправки.
    double rotation = 0; ///< Поворот шага против часовой стрелки в осях трека, рад.
};

/** @brief Вес режима сильного разброса скорости в проекции на землю.
 * @param energy Средний квадрат изменения угловой скорости, (рад/с)².
 * @param height Высота контроллера, м.
 * @return Плавный переход от 0 до 1 при росте разброса с 2 до 2,5 м/с. */
inline double phase_noise_weight(double energy, double height)
{
    const double noise = std::isfinite(height) ? height*std::sqrt(energy) : 0.;
    return std::fmin(1.,std::fmax(0.,(noise-2.)/0.5));
}

/** @brief Смешивает изменения курса от ATT и гироскопа без ожидания будущих кадров.
 * @param s Состояние одного маршрута.
 * @param t Время текущей экспозиции, с.
 * @param epoch Эпоха часов контроллера.
 * @param roll Крен, рад.
 * @param pitch Тангаж, рад.
 * @param yaw Курс ATT по часовой стрелке, рад, либо NaN при потере синхронизации.
 * @param data Отсчёты в порядке времени, допускается перекрытие соседних окон.
 * @param count Число отсчётов.
 * @param bias_y Ноль вокруг правой оси, рад/с.
 * @param bias_z Ноль вокруг нижней оси, рад/с.
 * @param height_m Высота по контроллеру, м. Без высоты сохраняем исходный масштаб.
 * @param tilt_gain Включить экспериментальную зависимость масштаба от тангажа на стенде.
 * @return Поворот метрического шага в осях предыдущей экспозиции, рад.
 */
inline double phase_heading_update(PhaseHeading &s, double t, unsigned epoch,
                                   double roll, double pitch, double yaw,
                                   const PhaseGyro *data, int count,
                                   double bias_y = 0, double bias_z = 0, double height_m = NAN,
                                   bool tilt_gain = false)
{
    const double weight = tilt_gain ? 0.9 : 0.8;
    const double gap = 0.2;
    const double turn = 6.283185307179586;
    if (epoch != s.epoch || t <= s.t) s = PhaseHeading{};
    s.epoch = epoch;
    if (!std::isfinite(t+roll+pitch+yaw) || std::cos(pitch) < 0.2) {
        s.t = s.sample_t = s.anchor = NAN;
        return s.rotation;
    }
    const bool paired = std::isfinite(s.t) && t-s.t <= gap;
    if (!paired) {
        // После паузы не приписываем гироскопу поворот за неизвестный интервал.
        s.poses = 0;
        s.matched = s.sample_t = s.anchor = NAN;
        s.integral = 0;
    } else {
        yaw = s.yaw + std::remainder(yaw-s.yaw, turn);
    }
    double at_prev = NAN;
    const double before = s.sample_t;
    for (int i=0; i<count; ++i) {
        const PhaseGyro &v = data[i];
        if (!std::isfinite(v.t+v.y+v.z) || v.t <= s.sample_t || v.t > t || t-v.t > gap) continue;
        const double f = paired && v.t < t ? std::fmin(1., (t-v.t)/(t-s.t)) : 0.;
        double r = roll + f*std::remainder(s.roll-roll,turn);
        double p = pitch + f*(s.pitch-pitch);
        // Запоздалый поток проецируем на позу момента измерения.
        if (paired && s.t-v.t > .04) {
            PhaseHeading::Pose hi{s.t,s.roll,s.pitch,s.yaw};
            for (int j=0; j<s.poses; ++j) {
                const auto &lo = s.past[j];
                if (lo.t <= v.t) {
                    const double u = (hi.t-v.t)/(hi.t-lo.t);
                    r = hi.roll + u*std::remainder(lo.roll-hi.roll,turn);
                    p = hi.pitch + u*(lo.pitch-hi.pitch);
                    break;
                }
                hi = lo;
            }
        }
        const double w = ((v.y-bias_y)*std::sin(r) + (v.z-bias_z)*std::cos(r))/std::cos(p);
        const double dt = v.t-s.sample_t;
        if (dt > 0 && dt <= gap) {
            // Высота переводит дрожание угловой скорости в оценку разброса на земле.
            // Ограничиваем вклад одиночного выброса и поправку общего угла тремя процентами.
            const double dw = w-s.rate;
            s.rate_energy += (std::fmin(0.15*0.15, dw*dw)-s.rate_energy)*(dt/10.);
            const double mix = phase_noise_weight(s.rate_energy,height_m);
            s.gain = 1.-(0.03/weight)*mix;
            if (tilt_gain && std::isfinite(height_m)) {
                // На спокойном участке учитываем наклон до 20°. При большом разбросе
                // используем отдельный предел. Оба коэффициента проверены на ПК.
                const double tilt = std::fmin(1.,std::abs(p)/0.35);
                s.gain = 1.-(0.006*tilt*(1.-mix)+0.028*mix)/weight;
            }
            const double mean = 0.5*(s.rate+w)*s.gain;
            if (s.sample_t <= s.t && s.t <= v.t)
                at_prev = s.integral + mean*(s.t-s.sample_t);
            s.integral += mean*dt;
        } else {
            s.anchor = NAN;
            s.integral = 0;
        }
        s.sample_t = v.t;
        s.rate = w;
    }
    // В задержанном потоке разрешаем продление скорости максимум на один кадр.
    if (paired && s.sample_t <= s.t && s.t-s.sample_t <= 0.04)
        at_prev = s.integral + s.gain*s.rate*(s.t-s.sample_t);
    double match_t = s.t, match_yaw = s.yaw;
    if (paired && !std::isfinite(at_prev) && s.sample_t != before &&
        s.sample_t < s.t && t-s.sample_t <= .100001) {
        // Вместо дальнего прогноза сравниваем интеграл с курсом на той же метке.
        PhaseHeading::Pose hi{s.t,s.roll,s.pitch,s.yaw};
        for (int j=0; j<s.poses; ++j) {
            const auto &lo = s.past[j];
            if (lo.t <= s.sample_t) {
                match_t = s.sample_t;
                match_yaw = lo.yaw + (hi.yaw-lo.yaw)*(match_t-lo.t)/(hi.t-lo.t);
                at_prev = s.integral;
                break;
            }
            hi = lo;
        }
    }
    if (paired && std::isfinite(at_prev) && !(match_t <= s.matched)) {
        s.matched = match_t;
        const double delta = match_yaw-at_prev;
        if (!std::isfinite(s.anchor)) s.anchor = delta-s.rotation/weight;
        s.rotation = weight*(delta-s.anchor);
    }
    if (paired) {
        if (s.poses < 4) ++s.poses;
        for (int i=s.poses-1; i>0; --i) s.past[i]=s.past[i-1];
        s.past[0] = {s.t,s.roll,s.pitch,s.yaw};
    }
    s.t=t;
    s.roll=roll;
    s.pitch=pitch;
    s.yaw=yaw;
    return s.rotation;
}
