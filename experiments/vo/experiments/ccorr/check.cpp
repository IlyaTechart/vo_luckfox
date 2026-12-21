/** @file check.cpp
 * @brief Проверяет направление сдвига, яркость и отказ при неоднозначном совпадении. */
#include "ccorr.h"
#include "phase_masked.h"
#include <opencv2/imgproc.hpp>
#include <cstdio>

/** @brief Проверить пару синтетических кадров на известный сдвиг или ожидаемый отказ.
 * @param[in] image Опора CV_8UC1. @param[in] dx Горизонтальный перенос текстуры, пикс.
 * @param[in] dy Вертикальный перенос текстуры, пикс. @param[in] accept Ожидается принятие.
 * @param[in] min_gap Проверяемый порог разницы пиков.
 * @return true при совпадении статуса и точности до 0,4 пикселя малой копии. */
static bool check(const cv::Mat &image, double dx, double dy, bool accept,
                  double min_gap = CCORR_DEFAULT_PEAK_GAP)
{
    cv::Mat shifted;
    cv::warpAffine(image, shifted, cv::Matx23d(1,0,dx,0,1,dy), image.size());
    shifted.convertTo(shifted, CV_8U, 0.8, 20);
    MaskedPhaseResult result;
    bool ok = ccorr_compare(image, shifted, 30, 30, result, true, min_gap);
    if (ok == accept && (!ok || cv::norm(result.delta / 30 - cv::Point2d(dx,dy)) < 0.4)) return true;
    fprintf(stderr,"dx %.2f dy %.2f: accepted %d, shift %.2f %.2f\n",
            dx,dy,ok,result.delta.x/30,result.delta.y/30);
    return false;
}

/** @brief Проверить оба знака сдвига, однотонный кадр, повторяющийся узор и край поиска.
 * @return Ноль при выполнении всех проверок. */
int main()
{
    cv::Mat image(36,64,CV_8U);
    cv::RNG random(1234);
    random.fill(image, cv::RNG::UNIFORM, 20, 220);
    if (!check(image,3.25,-1.75,true) || !check(image,-2,3,true) ||
        !check(image,3.25,-1.75,false,2.0) || !check(image,16,0,false,0.0)) return 1;
    cv::Mat tile=image(cv::Rect(0,0,4,4)).clone();
    cv::repeat(tile,9,16,image);
    if (!check(image,0,0,false)) return 1;
    image.setTo(91);
    return check(image,0,0,false) ? 0 : 1;
}
