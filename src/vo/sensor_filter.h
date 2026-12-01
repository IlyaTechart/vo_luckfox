/** @file sensor_filter.h
 * @brief Лёгкое причинное сглаживание измерений IMU на шкале времени камеры.
 */
#pragma once
#include <cmath>
#include "tracker.h"

/** @brief Вес предыдущей оценки в экспоненциальном фильтре с заданной постоянной времени.
 * @param[in] dt Интервал между измерениями, с.
 * @param[in] tau_ms Постоянная времени, мс; ноль отключает фильтр.
 * @return Вес от 0 до 1; при первом измерении, разрыве или повторе метки — 0.
 */
inline double imu_previous_weight(double dt, double tau_ms)
{
    return tau_ms > 0 && dt > 0 && dt <= 0.2 ? std::exp(-1000 * dt / tau_ms) : 0.0;
}

/** @brief История наклона одного потока кадров; курс передаётся без сглаживания. */
struct TiltFilter {
    double time = NAN; ///< Метка последнего достоверного измерения, с.
    ImuSample previous = {}; ///< Сглаженные углы для следующего шага.

    /** @brief Сглаживает крен и тангаж по короткой дуге, сбрасывает историю при потере IMU.
     * @param[in] sample Углы на момент экспозиции, рад.
     * @param[in] t Время экспозиции на монотонных часах, с.
     * @param[in] tau_ms Постоянная времени сглаживания наклонов, мс.
     * @return Копия измерения с обработанными наклонами.
     */
    ImuSample update(ImuSample sample, double t, double tau_ms)
    {
        const double weight = imu_previous_weight(t - time, tau_ms);
        if (sample.valid && weight > 0) {
            const double turn = 2 * CV_PI;
            sample.roll += weight * std::remainder(previous.roll - sample.roll, turn);
            sample.pitch += weight * std::remainder(previous.pitch - sample.pitch, turn);
        }
        time = sample.valid ? t : NAN;
        previous = sample;
        return sample;
    }
};
