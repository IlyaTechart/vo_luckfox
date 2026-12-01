/** @file ccorr.cpp
 * @brief Сравнение шаблона по ZNCC с проверкой неоднозначности и субпиксельным уточнением. */
#include "ccorr.h"
#include "phase_masked.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>

/** @brief Оценить положение вершины параболы на трёх отсчётах.
 * @param[in] left Левый отсчёт. @param[in] peak Максимум. @param[in] right Правый отсчёт.
 * @return Поправка к положению максимума в пикселях копии. */
static double peak_offset(double left, double peak, double right)
{
    const double curvature = 2 * (left + right - 2 * peak);
    return curvature < -1e-9 ? std::clamp((left - right) / curvature, -0.5, 0.5) : 0;
}

bool ccorr_compare(const cv::Mat &previous, const cv::Mat &current, double scale_x,
                   double scale_y, MaskedPhaseResult &result, bool debug, double min_peak_gap)
{
    const int mx = previous.cols / 4, my = previous.rows / 4;
    const cv::Rect box(mx, my, previous.cols - 2 * mx, previous.rows - 2 * my);
    result.min_response = 0.70;
    if (box.width < 8 || box.height < 8) return false;
    cv::Mat templ = previous(box);
    cv::Scalar sigma;
    cv::meanStdDev(templ, cv::noArray(), sigma);
    // Для почти однотонного шаблона нормировка усиливает шум.
    if (sigma[0] < 2.0) return false;
    cv::Mat scores;
    cv::matchTemplate(current, templ, scores, cv::TM_CCOEFF_NORMED);
    cv::Point p;
    cv::minMaxLoc(scores, nullptr, &result.response, nullptr, &p);
    if (debug) {
        cv::Mat gray;
        scores.convertTo(gray, CV_8U, 127.5, 127.5);
        cv::applyColorMap(gray, result.peak, cv::COLORMAP_JET);
        cv::circle(result.peak, p, 2, cv::Scalar(0, 255, 0));
    }
    if (result.response < result.min_response || p.x == 0 || p.y == 0 ||
        p.x + 1 == scores.cols || p.y + 1 == scores.rows) return false;
    cv::meanStdDev(current(cv::Rect(p, box.size())), cv::noArray(), sigma);
    if (sigma[0] < 2.0) return false;
    // Исключаем окрестность основного пика при поиске второго совпадения.
    cv::Mat side(scores.size(), CV_8U, cv::Scalar(255));
    side(cv::Rect(p.x - 2, p.y - 2, 5, 5) & cv::Rect(cv::Point(), scores.size())).setTo(0);
    double second;
    cv::minMaxLoc(scores, nullptr, &second, nullptr, nullptr, side);
    cv::Scalar mean, dev;
    cv::meanStdDev(scores, mean, dev, side);
    result.psr = dev[0] > 1e-9 ? (result.response - mean[0]) / dev[0] : 0;
    if (result.response - second < min_peak_gap) return false;
    const double dx = peak_offset(scores.at<float>(p.y, p.x-1), result.response, scores.at<float>(p.y, p.x+1));
    const double dy = peak_offset(scores.at<float>(p.y-1, p.x), result.response, scores.at<float>(p.y+1, p.x));
    result.delta = {(p.x - mx + dx) * scale_x, (p.y - my + dy) * scale_y};
    return true;
}
