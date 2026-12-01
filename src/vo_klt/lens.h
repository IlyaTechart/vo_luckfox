/** @file lens.h
 * @brief Калиброванная модель объектива для координат точек бортового KLT. */
#pragma once
#include <opencv2/core.hpp>

/** @brief Внутренние параметры для полного кадра 1920×1080 и коэффициенты OpenCV. */
struct KltLens {
    double fx = 0, fy = 0; ///< Фокус в пикселях. Нулевой fx отключает коррекцию.
    double cx = 0, cy = 0; ///< Главная точка исходного кадра, пиксели.
    double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0; ///< Радиальная и тангенциальная дисторсия.
};
/** @brief Прочитать профиль из vo.cfg.
 * @param[in] text Девять чисел через запятую или 0 для отключения.
 * @param[out] lens Профиль обновляется при успехе. @return true при успехе. */
bool klt_lens_parse(const char *text, KltLens &lens);
/** @brief Пересчитать матрицу камеры при масштабировании всего изображения.
 * @param[in] lens Профиль Full HD. @param[in] size Размер рабочего кадра.
 * @return Профиль в пикселях рабочего кадра. */
KltLens klt_lens_resize(KltLens lens, cv::Size size);
/** @brief Получить идеальные нормированные координаты луча.
 * @param[in] lens Активный профиль. @param[in] pixel Координаты на сыром кадре.
 * @return (X/Z,Y/Z) в системе камеры. */
cv::Point2d klt_lens_ray(const KltLens &lens, cv::Point2f pixel);
/** @brief Спроецировать луч на исходное изображение с дисторсией.
 * @param[in] lens Активный профиль. @param[in] ray Нормированные координаты луча.
 * @return Пиксель сырого кадра. */
cv::Point2f klt_lens_pixel(const KltLens &lens, cv::Point2d ray);
