/**
 * @file overlay.h
 * @brief Цветные пометки на сером кадре прямо в формате кодера NV12 (без перевода в BGR).
 *
 * Кадр NV12 — это две плоскости:
 *  - Y  — яркость, полный размер w×h (сюда кладём серый кадр алгоритма);
 *  - UV — цвет, половинный размер (w/2)×(h/2), пары U,V на каждый квадрат 2×2 пикселя.
 * У серого кадра вся плоскость UV = 128 («цвета нет»). Чтобы нарисовать, например, зелёную
 * линию, рисуем её на Y нужной яркостью, а на UV — в тех же местах (координаты / 2) значениями
 * U,V зелёного цвета. Так не нужно переводить весь кадр в цветной BGR и обратно.
 */
#ifndef OVERLAY_H
#define OVERLAY_H

#include <opencv2/core.hpp>

/**
 * @brief Цвета пометок.
 */
enum OvColor {
    OV_GREEN,   ///< зелёный — точка отслеживается, текст
    OV_YELLOW,  ///< жёлтый — путь точки, место выбора
    OV_RED,     ///< красный — ошибки, потери
    OV_WHITE    ///< белый
};

/**
 * @brief Картинка для рисования: плоскости кадра NV12 и масштаб координат.
 */
struct Overlay {
    cv::Mat y;      ///< плоскость яркости CV_8UC1 w×h
    cv::Mat uv;     ///< плоскость цвета CV_8UC2 (w/2)×(h/2)
    float   scale;  ///< во сколько раз картинка больше кадра алгоритма (координаты точек умножаются на него)
};

/**
 * @brief Отрезок. Координаты — в пикселях кадра алгоритма (умножаются на ov.scale).
 */
void ov_line(Overlay &ov, cv::Point2f a, cv::Point2f b, OvColor c, int thick);

/**
 * @brief Окружность. Центр — в координатах кадра алгоритма, радиус — в пикселях картинки.
 */
void ov_circle(Overlay &ov, cv::Point2f center, int radius, OvColor c, int thick);

/**
 * @brief Квадрат со стороной side (в пикселях кадра алгоритма) вокруг точки center.
 */
void ov_square(Overlay &ov, cv::Point2f center, float side, OvColor c, int thick);

/**
 * @brief Крестик размером size пикселей картинки. Центр — в координатах кадра алгоритма.
 */
void ov_cross(Overlay &ov, cv::Point2f center, int size, OvColor c, int thick);

/**
 * @brief Строка текста у левого края картинки (фон под текстом готовит вызывающий — тёмная полоса).
 * @param line номер строки сверху (0, 1, ...): высота строки — ov_line_height()
 */
void ov_text(Overlay &ov, int line, const char *text, OvColor c);

/**
 * @brief Высота строки текста (пикселей) для картинки шириной w.
 * @param w ширина картинки
 * @return высота строки
 */
int ov_line_height(int w);

#endif
