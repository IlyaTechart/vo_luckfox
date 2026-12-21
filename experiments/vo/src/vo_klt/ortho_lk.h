/** @file ortho_lk.h
 * @brief Сдвиг выровненных карт по четырём локальным окнам Лукаса — Канаде.
 * После ortho_lk_open вызывайте ortho_lk из потока трекера, затем ortho_lk_close.
 */
#pragma once
#include "../vo_phase/phase_masked.h"

/** @brief Выделить рабочие ячейки после запуска MPI на плате.
 * @return false, если запрошенный ускоритель недоступен.
 */
bool ortho_lk_open();

/** @brief Освободить ячейки перед завершением MPI. */
void ortho_lk_close();

/** @brief Оценить остаточный перенос после компенсации IMU и прогноза.
 * @param ref,cur Общая видимая часть горизонтальных карт CV_32F или CV_8U.
 * @param sx,sy Размер пикселя ортокарты в пикселях исходной камеры.
 * @param[out] result Сдвиг текстуры без прогноза и оценка согласованности.
 * @return true при подтверждённом переносе хотя бы в двух окнах.
 */
bool ortho_lk(const cv::Mat &ref, const cv::Mat &cur, double sx, double sy,
              MaskedPhaseResult &result);
