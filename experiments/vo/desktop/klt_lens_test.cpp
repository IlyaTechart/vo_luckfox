/** @file klt_lens_test.cpp
 * @brief Проверка геометрии KLT относительно calib3d, доступной на ПК. */
#include "lens.h"
#include <opencv2/calib3d.hpp>
#include <cstdio>

/** @brief Сравнить лучи и обратную проекцию по всему рабочему кадру.
 * @param[in] profile Профиль для 1920×1080. @param[in] size Размер кадра KLT.
 * @return Максимальная ошибка в пикселях. */
static double grid_error(const KltLens &profile, cv::Size size)
{
    const KltLens lens = klt_lens_resize(profile, size);
    cv::Vec<double,5> d(profile.k1, profile.k2, profile.p1, profile.p2, profile.k3);
    cv::Matx33d k(profile.fx, 0, profile.cx, 0, profile.fy, profile.cy, 0, 0, 1);
    double sx = size.width/1920.0, sy = size.height/1080.0;
    double worst = 0;
    for (int y = 0; y <= 14; ++y) {
        for (int x = 0; x <= 24; ++x) {
            cv::Point2f pixel(x*(size.width-1)/24.f, y*(size.height-1)/14.f);
            std::vector<cv::Point2d> raw{{(pixel.x+.5)/sx-.5, (pixel.y+.5)/sy-.5}}, expected;
            cv::undistortPoints(raw, expected, k, d, cv::noArray(), cv::noArray(),
                                {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-13});
            cv::Point2d ray = klt_lens_ray(lens, pixel);
            worst = std::max(worst, lens.fx * cv::norm(ray - expected.front()));
            worst = std::max(worst, cv::norm(klt_lens_pixel(lens, ray) - pixel));
        }
    }
    return worst;
}

/** @brief Проверить порядок коэффициентов, оба размера VO и отключение модели.
 * @return 0 при расхождении с эталоном меньше 0,01 пикселя. */
int main()
{
    KltLens lens;
    if (!klt_lens_parse("1437,1437.2,912.7,592.6,-0.40048,0.16137,-0.00031,-0.00085,0", lens))
        return 1;
    for (cv::Size size : {cv::Size(1920,1080), cv::Size(320,180)}) {
        double error = grid_error(lens, size);
        std::printf("%dx%d: %.6f px\n", size.width, size.height, error);
        if (!(error < .01)) return 1;
    }
    return klt_lens_parse("1,2,3", lens) || !klt_lens_parse("0", lens) || lens.fx != 0;
}
