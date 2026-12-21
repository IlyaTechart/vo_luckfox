/** @file laser_spot.h
 * @brief Поиск лазерного пятна M01 на сером изображении камеры.
 */
#pragma once
#include <opencv2/imgproc.hpp>
#include <cmath>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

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
    // На Full HD маска 115×180 помещается в локальный буфер. При пустом
    // пороге не вызываем поиск контуров. Координаты выборок остаются прежними.
    uchar storage[115*180];
    cv::Mat mask;
    if (w==115 && h==180) mask=cv::Mat(h,w,CV_8U,storage);
    else mask.create(h,w,CV_8U);
    unsigned found=0;
#ifdef __ARM_NEON
    uint8x16_t flags=vdupq_n_u8(0);
#endif
    for (int y = 0; y < h; ++y) {
        const uchar *src = gray.ptr<uchar>(y0 + y * step) + x0;
        uchar *dst = mask.ptr<uchar>(y);
        int x=0;
#ifdef __ARM_NEON
        if (step==4) {
            for (; x+16<=w; x+=16) {
                const uint8x16_t samples=vld4q_u8(src+4*x).val[0];
                const uint8x16_t hit=vcgeq_u8(samples,vdupq_n_u8(210));
                flags=vorrq_u8(flags,hit);
                vst1q_u8(dst+x,hit);
            }
        }
#endif
        for (; x<w; ++x) {
            dst[x]=src[x*step]>=210 ? 255 : 0;
            found|=dst[x];
        }
    }
#ifdef __ARM_NEON
    const uint64x1_t hits=vreinterpret_u64_u8(vorr_u8(vget_low_u8(flags),vget_high_u8(flags)));
    if (vget_lane_u64(hits,0)) found=1;
#endif
    if (!found) return {};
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
