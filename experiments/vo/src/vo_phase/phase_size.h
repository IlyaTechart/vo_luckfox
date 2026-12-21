/** @file phase_size.h
 * @brief Геометрия рабочей копии для фазовой корреляции на ПК и плате.
 */
#pragma once
#include <opencv2/core.hpp>

inline const cv::Size PHASE_DEFAULT_SIZE(64, 36); ///< Полный вид камеры 16:9 в штатном режиме ФК.

/** @brief Выбрать размер копии, сохраняя пропорции исходного кадра.
 * @param[in] frame Размер исходного непустого кадра.
 * @param[in] width Настроенная ширина копии в пикселях.
 * @return Размер рабочей копии всего кадра.
 */
inline cv::Size phase_copy_size(cv::Size frame, int width)
{
    return cv::Size(width, cvRound(frame.height * double(width) / frame.width));
}
