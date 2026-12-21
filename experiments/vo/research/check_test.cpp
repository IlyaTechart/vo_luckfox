/** @file check_test.cpp
 * @brief Контроль голосования по отдельным полоскам. Запуск ctest -R five_check.
 */
#include "../src/vo_phase/five.h"
#include "../src/vo_phase/five_fit.h"
#include "../src/vo_phase/ortho.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

KltLens phase_ortho_lens{1000,1000,959.5,539.5}; ///< Синтетическая камера без дисторсии.
#include "../src/vo_phase/five_check.inc"

/** @brief Формирует пары со сдвигом и сменой яркости для двух контрольных полос.
 * @param h Опора. @param n Число текстурных областей. @param shift Истинный сдвиг.
 */
static void synth(FiveHistory &h,int n,cv::Point shift)
{
    cv::RNG random(512);
    five_strip=cv::Mat(5*156,184,CV_8U,cv::Scalar(0));
    for (int i=0;i<5;i++) {
        for (int side=0;side<2;side++) {
            cv::Mat &ref=h.check[i][side];
            ref=cv::Mat(20,24,CV_8U,cv::Scalar(45));
            if (i<n) random.fill(ref,cv::RNG::UNIFORM,20,180);
            const cv::Rect roi(side?132:28,68,24,20);
            cv::Mat right=five_patch(i)(roi+shift);
            ref.convertTo(right,CV_8U,1.1,15);
        }
    }
}

/** @brief Проверяет правильный знак, отсутствие информативной текстуры и защиту полей.
 * @return Ноль при совпадении всех решений с известной истиной. */
int main()
{
    const auto eye=cv::Matx33d::eye();
    FiveHistory history;
    FiveFit candidate[3];
    candidate[1].delta={2,-3};
    candidate[2].delta={-2,3};
    for (int count=0;count<=5;count++) {
        synth(history,count,{2,-3});
        if (five_validate(eye,eye,1000,history,{},candidate,3)!=(count>=2)) return 1;
    }
    synth(history,5,{-2,3});
    if (five_validate(eye,eye,1000,history,{},candidate,3)!=2) return 2;
    if (five_validate(eye,eye,1000,history,{0,0,1920,1080},candidate,3)) return 3;
    candidate[1].delta={450,0};
    if (five_validate(eye,eye,1000,history,{},candidate,3)) return 4;
    return 0;
}
