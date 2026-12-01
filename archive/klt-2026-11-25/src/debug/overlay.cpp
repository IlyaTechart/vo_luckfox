/**
 * @file overlay.cpp
 * @brief Реализация цветных пометок в плоскостях Y и UV кадра NV12.
 *
 * Каждая функция рисует фигуру дважды: на Y (яркость цвета) и на UV (цветовые составляющие,
 * координаты и размеры делятся на 2, потому что UV в 2 раза меньше).
 */
#include <opencv2/imgproc.hpp>
#include "overlay.h"

/**
 * @brief Цвет в составляющих Y, U, V (стандарт BT.601).
 */
struct Yuv {
    unsigned char y, u, v;
};

/**
 * @brief Перевести наш цвет в Y, U, V.
 * @param c цвет
 * @return составляющие цвета
 */
static Yuv to_yuv(OvColor c)
{
    switch (c) {
    case OV_GREEN:  return { 145,  54,  34 };
    case OV_YELLOW: return { 210,  16, 146 };
    case OV_RED:    return {  81,  90, 240 };
    default:        return { 235, 128, 128 };
    }
}

/**
 * @brief Толщина линии на плоскости UV (она в 2 раза меньше): не меньше 1 пикселя.
 */
static int half(int thick)
{
    return thick / 2 > 0 ? thick / 2 : 1;
}

void ov_line(Overlay &ov, cv::Point2f a, cv::Point2f b, OvColor c, int thick)
{
    Yuv col = to_yuv(c);
    a *= ov.scale;
    b *= ov.scale;
    cv::line(ov.y, a, b, cv::Scalar(col.y), thick);
    cv::line(ov.uv, a * 0.5f, b * 0.5f, cv::Scalar(col.u, col.v), half(thick));
}

void ov_circle(Overlay &ov, cv::Point2f center, int radius, OvColor c, int thick)
{
    Yuv col = to_yuv(c);
    center *= ov.scale;
    cv::circle(ov.y, center, radius, cv::Scalar(col.y), thick);
    cv::circle(ov.uv, center * 0.5f, radius / 2, cv::Scalar(col.u, col.v), half(thick));
}

void ov_square(Overlay &ov, cv::Point2f center, float side, OvColor c, int thick)
{
    Yuv col = to_yuv(c);
    center *= ov.scale;
    float h = side * ov.scale / 2;
    cv::Rect2f r(center.x - h, center.y - h, 2 * h, 2 * h);
    cv::rectangle(ov.y, r, cv::Scalar(col.y), thick);
    cv::Rect2f r2(r.x / 2, r.y / 2, r.width / 2, r.height / 2);
    cv::rectangle(ov.uv, r2, cv::Scalar(col.u, col.v), half(thick));
}

void ov_cross(Overlay &ov, cv::Point2f center, int size, OvColor c, int thick)
{
    Yuv col = to_yuv(c);
    center *= ov.scale;
    cv::drawMarker(ov.y, center, cv::Scalar(col.y), cv::MARKER_CROSS, size, thick);
    cv::drawMarker(ov.uv, center * 0.5f, cv::Scalar(col.u, col.v), cv::MARKER_CROSS, size / 2, half(thick));
}

/**
 * @brief Размер шрифта для картинки шириной w: 0,4 для 960 пикселей, 0,8 для 1920.
 */
static double font_scale(int w)
{
    return w / 2400.0;
}

int ov_line_height(int w)
{
    return (int)(30 * font_scale(w)) + 6;
}

void ov_text(Overlay &ov, int line, const char *text, OvColor c)
{
    Yuv col = to_yuv(c);
    double font = font_scale(ov.y.cols);
    int thick = 1;
    int step = ov_line_height(ov.y.cols);
    cv::Point org(8, step * (line + 1) - 4);
    // Текст пишется на тёмную полосу (её готовит вызывающий, см. render_text в vo_main.cpp).
    // Обводку текстом не делаем: putText в opencv-mobile (свой встроенный шрифт) не учитывает
    // толщину и работает медленно, поэтому его вызываем как можно реже.
    // Сам текст — ярче, чем «честная» яркость цвета, чтобы выделялся на тёмном фоне.
    int bright = col.y < 200 ? 200 : col.y;
    cv::putText(ov.y, text, org, cv::FONT_HERSHEY_SIMPLEX, font, cv::Scalar(bright), thick);
    cv::putText(ov.uv, text, org / 2, cv::FONT_HERSHEY_SIMPLEX, font / 2, cv::Scalar(col.u, col.v), half(thick));
}
