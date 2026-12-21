/** @file laser_spot.h
 * @brief Поиск лазерного пятна M01 на сером изображении камеры.
 */
#pragma once
#include <opencv2/imgproc.hpp>
#include <cmath>

/** @brief Находит компактное насыщенное ядро в зоне луча и добавляет ореол и нижний шлейф.
 * @param[in] gray Неизменяемый кадр камеры CV_8UC1 до отладочных надписей.
 * @return Область в координатах кадра или пустой прямоугольник при отсутствии кандидата.
 */
inline cv::Rect m01_spot(const cv::Mat &gray)
{
    const int step = std::max(1, gray.cols / 480);
    const int x0 = gray.cols * 40 / 100, y0 = gray.rows / 20;
    int w = (gray.cols * 64 / 100 - x0) / step;
    int h = (gray.rows * 72 / 100 - y0) / step;
    if (w < 8 || h < 8) return {};
    cv::Mat mask(h, w, CV_8U);
    for (int y = 0; y < h; ++y) {
        const uchar *src = gray.ptr<uchar>(y0 + y * step) + x0;
        uchar *dst = mask.ptr<uchar>(y);
        for (int x = 0; x < w; ++x) dst[x] = src[x * step] >= 210 ? 255 : 0;
    }
    std::vector<std::vector<cv::Point>> blobs;
    cv::findContours(mask, blobs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    cv::Rect best;
    double score = 0;
    for (const auto &blob : blobs) {
        cv::Rect b = cv::boundingRect(blob);
        if (b.width * step > gray.cols * .065 || b.height * step > gray.rows * .11 ||
            b.width > 5 * b.height || b.height > 3 * b.width) continue;
        double area = cv::contourArea(blob);
        if (area < 1 || area / b.area() < .35) continue;
        cv::Rect core(x0 + step*b.x, y0 + step*b.y, step*b.width, step*b.height);
        int pad = std::max(4*step, std::max(core.width, core.height)/2);
        cv::Rect padded(core.x-pad, core.y-pad, core.width+2*pad, core.height+2*pad);
        padded &= cv::Rect(0,0,gray.cols,gray.rows);
        double contrast = cv::mean(gray(core))[0] - cv::mean(gray(padded))[0];
        if (contrast < 30) continue;
        double dx = (core.x + core.width*.5)/gray.cols - .51;
        double rank = area * contrast / (1 + 250*dx*dx);
        if (rank <= score) continue;
        score = rank;
        best = padded;
        best.height += std::max(core.height, core.width);
    }
    return best & cv::Rect(0,0,gray.cols,gray.rows);
}
