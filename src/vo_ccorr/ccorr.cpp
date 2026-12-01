/** @file ccorr.cpp
 * @brief Поиск переноса текстуры на CPU через OpenCV, режим vo -vo-mode ccorr. */
#include "ccorr.h"
#include "phase_masked.h"
#include <algorithm>
#include <opencv2/imgproc.hpp>

/** @brief Уточнить вершину параболы по соседям целочисленного максимума.
 * @param before Отклик слева или сверху.
 * @param center Отклик в максимуме.
 * @param after Отклик справа или снизу.
 * @return Поправка вдоль одной оси в пикселях малой копии. */
static double refine_peak(double before, double center, double after)
{
    const double curvature = 2.0 * (before + after - 2.0 * center);
    if (curvature >= -1e-9) return 0;
    return std::clamp((before - after) / curvature, -0.5, 0.5);
}

bool ccorr_compare(const cv::Mat &previous, const cv::Mat &current, double scale_x,
                   double scale_y, MaskedPhaseResult &result, bool debug, double min_peak_gap)
{
    result.delta = {};
    result.response = result.psr = 0;
    result.min_response = 0.70;
    result.peak.release();
    if (previous.type() != CV_8UC1 || current.type() != CV_8UC1 ||
        previous.size() != current.size()) return false;

    // Равные поля по обе стороны сохраняют центр и при нечётной ширине ROI.
    const cv::Point origin(previous.cols / 4, previous.rows / 4);
    const cv::Rect box(origin, cv::Point(previous.cols, previous.rows) - origin);
    if (box.width < 8 || box.height < 8) return false;
    const cv::Mat pattern = previous(box);
    cv::Scalar sigma;
    cv::meanStdDev(pattern, cv::noArray(), sigma);
    if (sigma[0] < 2.0) return false;

    cv::Mat scores;
    cv::matchTemplate(current, pattern, scores, cv::TM_CCOEFF_NORMED);
    cv::Point peak;
    cv::minMaxLoc(scores, nullptr, &result.response, nullptr, &peak);
    if (debug) {
        cv::Mat gray;
        scores.convertTo(gray, CV_8U, 127.5, 127.5);
        cv::applyColorMap(gray, result.peak, cv::COLORMAP_JET);
        cv::circle(result.peak, peak, 2, cv::Scalar(0, 255, 0));
    }
    // На краю неизвестно, где лежит максимум за пределами поиска.
    if (result.response < result.min_response || peak.x == 0 || peak.x == scores.cols - 1 ||
        peak.y == 0 || peak.y == scores.rows - 1) return false;
    cv::meanStdDev(current(cv::Rect(peak, box.size())), cv::noArray(), sigma);
    if (sigma[0] < 2.0) return false;

    // Соседние отсчёты той же вершины исключаем из оценки бокового фона.
    cv::Mat mask(scores.size(), CV_8U, cv::Scalar(255));
    const cv::Rect excluded(peak.x - 2, peak.y - 2, 5, 5);
    mask(excluded & cv::Rect(cv::Point(), scores.size())).setTo(0);
    double runner_up;
    cv::Scalar mean, deviation;
    cv::minMaxLoc(scores, nullptr, &runner_up, nullptr, nullptr, mask);
    cv::meanStdDev(scores, mean, deviation, mask);
    if (deviation[0] > 1e-9) result.psr = (result.response - mean[0]) / deviation[0];
    if (result.response - runner_up < min_peak_gap) return false;

    const float *row = scores.ptr<float>(peak.y);
    const double x = refine_peak(row[peak.x - 1], result.response, row[peak.x + 1]);
    const double y = refine_peak(scores.at<float>(peak.y - 1, peak.x), result.response,
                                 scores.at<float>(peak.y + 1, peak.x));
    result.delta.x = (peak.x - origin.x + x) * scale_x;
    result.delta.y = (peak.y - origin.y + y) * scale_y;
    return true;
}
