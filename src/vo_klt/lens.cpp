/** @file lens.cpp
 * @brief Модель Брауна для отдельных точек KLT без переразметки полного кадра. */
#include "lens.h"
#include <cmath>
#include <cstdlib>
#include <cstring>

bool klt_lens_parse(const char *text, KltLens &lens)
{
    KltLens parsed;
    if (std::strcmp(text, "0") != 0) {
        double *fields[] = {&parsed.fx, &parsed.fy, &parsed.cx, &parsed.cy, &parsed.k1,
                            &parsed.k2, &parsed.p1, &parsed.p2, &parsed.k3};
        for (int i = 0; i < 9; ++i) {
            char *end;
            *fields[i] = std::strtod(text, &end);
            if (end == text || !std::isfinite(*fields[i]) || *end != (i < 8 ? ',' : '\0'))
                return false;
            text = end + 1;
        }
        if (parsed.fx <= 0 || parsed.fy <= 0) return false;
    }
    lens = parsed;
    return true;
}

KltLens klt_lens_resize(KltLens lens, cv::Size size)
{
    const double sx = size.width / 1920.0, sy = size.height / 1080.0;
    lens.fx *= sx;
    lens.fy *= sy;
    lens.cx = (lens.cx + .5) * sx - .5;
    lens.cy = (lens.cy + .5) * sy - .5;
    return lens;
}

/** @brief Прямое искажение нормированных координат.
 * @param[in] l Коэффициенты объектива. @param[in] ray Идеальный луч.
 * @param[out] radial Радиальный множитель. @param[out] tangent Тангенциальный сдвиг. */
static void distortion(const KltLens &l, cv::Point2d ray, double &radial, cv::Point2d &tangent)
{
    double x = ray.x, y = ray.y, r2 = x*x + y*y;
    radial = 1 + r2 * (l.k1 + r2 * (l.k2 + r2 * l.k3));
    tangent.x = 2*l.p1*x*y + l.p2*(r2 + 2*x*x);
    tangent.y = l.p1*(r2 + 2*y*y) + 2*l.p2*x*y;
}

cv::Point2d klt_lens_ray(const KltLens &lens, cv::Point2f pixel)
{
    cv::Point2d measured((pixel.x-lens.cx)/lens.fx, (pixel.y-lens.cy)/lens.fy);
    cv::Point2d ray = measured;
    for (int i = 0; i < 16; ++i) {
        double radial;
        cv::Point2d tangent;
        distortion(lens, ray, radial, tangent);
        if (radial <= 0) break;
        cv::Point2d next = (measured-tangent) / radial;
        cv::Point2d delta = next-ray;
        ray = next;
        if (delta.dot(delta) < 1e-14) break;
    }
    return ray;
}

cv::Point2f klt_lens_pixel(const KltLens &lens, cv::Point2d ray)
{
    double radial;
    cv::Point2d tangent;
    distortion(lens, ray, radial, tangent);
    cv::Point2d p = ray*radial + tangent;
    return cv::Point2f(lens.fx*p.x + lens.cx, lens.fy*p.y + lens.cy);
}
