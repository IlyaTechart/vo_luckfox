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
    unsigned epoch = 0; ///< Эпоха синхронизации.
    double t = NAN, roll = 0, pitch = 0, yaw = 0; ///< Предыдущая экспозиция, с, и углы, рад.
    double sample_t = NAN, rate = 0; ///< Последний отсчёт, с, и скорость курса, рад/с.
    double integral = 0; ///< Изменение курса до последнего отсчёта, рад.
    double anchor = NAN; ///< Начальная разность ATT и интеграла с учётом прежней поправки.
    double rotation = 0; ///< Поворот шага против часовой стрелки в осях трека, рад.
};

/** @brief Смешивает изменения курса от ATT и гироскопа без ожидания будущих кадров.
 * @param s Состояние одного маршрута.
 * @param t Время текущей экспозиции, с.
 * @param epoch Эпоха часов контроллера.
 * @param roll Крен, рад.
 * @param pitch Тангаж, рад.
 * @param yaw Курс ATT по часовой стрелке, рад, либо NaN при потере синхронизации.
 * @param data Отсчёты в порядке времени, допускается перекрытие соседних окон.
 * @param count Число отсчётов.
 * @return Поворот метрического шага в осях предыдущей экспозиции, рад.
 */
inline double phase_heading_update(PhaseHeading &s, double t, unsigned epoch,
                                   double roll, double pitch, double yaw,
                                   const PhaseGyro *data, int count)
{
    const double weight = 0.8;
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
        s.sample_t = s.anchor = NAN;
        s.integral = 0;
    } else {
        yaw = s.yaw + std::remainder(yaw-s.yaw, turn);
    }
    double at_prev = NAN;
    for (int i=0; i<count; ++i) {
        const PhaseGyro &v = data[i];
        if (!std::isfinite(v.t+v.y+v.z) || v.t <= s.sample_t || v.t > t || t-v.t > gap) continue;
        const double f = paired && v.t < t ? std::fmin(1., (t-v.t)/(t-s.t)) : 0.;
        const double r = roll + f*std::remainder(s.roll-roll,turn);
        const double p = pitch + f*(s.pitch-pitch);
        const double w = (v.y*std::sin(r) + v.z*std::cos(r))/std::cos(p);
        const double dt = v.t-s.sample_t;
        if (dt > 0 && dt <= gap) {
            const double mean = 0.5*(s.rate+w);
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
        at_prev = s.integral + s.rate*(s.t-s.sample_t);
    if (paired && std::isfinite(at_prev)) {
        const double delta = s.yaw-at_prev;
        if (!std::isfinite(s.anchor)) s.anchor = delta-s.rotation/weight;
        s.rotation = weight*(delta-s.anchor);
    }
    s.t=t;
    s.roll=roll;
    s.pitch=pitch;
    s.yaw=yaw;
    return s.rotation;
}
