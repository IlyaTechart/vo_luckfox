/** @file ortho_zncc.h
 * @brief Измерение переноса на общей горизонтальной сетке в режиме vo_ccorr.
 */
#pragma once
#include <opencv2/core.hpp>

struct MaskedPhaseResult;

/** @brief Измерить остаток переноса текстуры после компенсации IMU и прогноза.
 * @param ref Опора CV_32FC1 или CV_8UC1, яркость 0…255 внутри общей видимой области.
 * @param cur Выровненная экспозиция того же размера и типа.
 * @param sx Исходных пикселей на шаг сетки по горизонтали.
 * @param sy Исходных пикселей на шаг сетки по вертикали.
 * @param gap Минимальный отрыв от второго пика.
 * @param[out] result Остаточный перенос в исходных пикселях, отклик и PSR.
 * @return true, если подтверждён однозначный внутренний максимум ZNCC.
 */
bool ortho_zncc(const cv::Mat &ref, const cv::Mat &cur, double sx, double sy,
                MaskedPhaseResult &result, double gap);
