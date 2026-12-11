/** @file inertial_track.h
 * @brief Объединение последовательных метрических решений орто-ФК с историей IMU.
 */
#pragma once
#include "../vo/metric_track.h"

/** @brief Обработать одну экспозицию в порядке записи.
 * @param raw Окончательное метрическое решение ФК. @param focal Фокус в пикселях исходного кадра.
 * @param out Трек с накопленной инерциальной поправкой. @return Источник этого шага для CSV.
 */
const char *phase_inertial_step(const MetricResult &raw,double focal,MetricResult &out);
