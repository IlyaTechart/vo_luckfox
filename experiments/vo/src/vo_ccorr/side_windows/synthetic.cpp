/** @file synthetic.cpp
 * @brief Проверка боковых окон на текстуре с однотонным центром. Запускать с экспериментальным ccorr.cpp. */
#include "ccorr.h"
#include "phase_masked.h"
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <cstdio>

/** @brief Перенести текстуру с известным сдвигом.
 * @param image Опорное изображение. @param dx Перенос вправо. @param dy Перенос вниз.
 * @return Текущий кадр с интерполяцией. */
static cv::Mat translate(const cv::Mat &image, double dx, double dy)
{
    cv::Mat current;
    cv::warpAffine(image, current, cv::Matx23d(1,0,dx,0,1,dy), image.size(),
                   cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
    return current;
}

/** @brief Проверить совпадения, ошибку и противоречивое движение боковых областей.
 * @return Ноль, если проверки пройдены. */
int main()
{
    cv::RNG rng(410);
    for (int blur : {1, 5, 9}) {
        int accepted = 0;
        double worst = 0;
        for (int i = 0; i < 40; ++i) {
            cv::Mat previous(36,64,CV_8U);
            rng.fill(previous, cv::RNG::UNIFORM, 20, 220);
            previous(cv::Rect(11,4,42,28)).setTo(110);
            cv::Mat current = translate(previous, (i%2 ? -1 : 1)*0.75, (i%4<2 ? -1 : 1)*1.25);
            // Имитация различия выдержек: направленный смаз только текущего кадра.
            cv::blur(current,current,cv::Size(blur,1));
            MaskedPhaseResult result;
            if (ccorr_compare(previous,current,1,1,result,false)) {
                ++accepted;
                cv::Point2d expected((i%2 ? -1 : 1)*0.75, (i%4<2 ? -1 : 1)*1.25);
                worst = std::max(worst, cv::norm(result.delta-expected));
            }
        }
        printf("blur=%d accepted=%d/40 max_error=%.3f\n",blur,accepted,worst);
        if ((blur==1 && accepted==0) || worst>1.0) return 1;
    }
    cv::Mat prev(36,64,CV_8U);
    rng.fill(prev, cv::RNG::UNIFORM, 10, 240);
    prev.colRange(14,50).setTo(120);
    cv::Mat current = translate(prev,0,2);
    translate(prev,0,-2).colRange(32,64).copyTo(current.colRange(32,64));
    MaskedPhaseResult result;
    if (ccorr_compare(prev,current,1,1,result,false)) return 2;
    prev.setTo(100);
    return ccorr_compare(prev,prev,1,1,result,false) ? 3 : 0;
}
