/** @file ortho.h @brief Горизонтальная проекция пары изображений IMX290 перед ФК. */
#pragma once
#include "../vo_klt/lens.h"

/** @brief Профиль объектива бортовой ФК, устанавливается перед началом захвата. */
extern KltLens phase_ortho_lens;
extern KltLens phase_rectify_lens; ///< Профиль обычной ФК, задан до первой экспозиции.

/** @brief Построить неизменную для сеанса карту плоского неискажённого изображения.
 * @param size Размер рабочей яркости. @param spacing Шаг по X и Y в единицах фокуса.
 * @param[out] map Координаты в исходной яркости. @param[out] mask Видимые пиксели.
 */
void phase_rectify_map(cv::Size size, cv::Point2d spacing, cv::Mat &map, cv::Mat &mask);

/** @brief Формирует пару карт на общей горизонтальной сетке в осях курса опоры.
 * @param a,b Уменьшенные исходные кадры.
 * @param ra,rb Ориентации камер в общей системе.
 * @param yaw Курс опорной камеры в радианах.
 * @param full Размер входного изображения. @param size Размер ортокарты.
 * @param focal Фокус в пикселях входного кадра.
 * @param hint Прогноз сдвига текстуры в эквивалентных пикселях.
 * @param[out] left,right Выровненные карты.
 * @param[out] mask Область с настоящими пикселями обеих карт.
 */
void phase_ortho_pair(const cv::Mat &a, const cv::Mat &b, cv::Matx33d ra, cv::Matx33d rb,
                      double yaw, cv::Size full, cv::Size size, double focal, cv::Point2d hint,
                      cv::Mat &left, cv::Mat &right, cv::Mat &mask);
