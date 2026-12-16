/** @file ortho_motion_test.cpp
 * @brief Проверка независимых измерителей на искусственном сдвиге.
 * Запуск через ctest -R ortho_motion в каталоге сборки ПК.
 */
#include "../src/vo_klt/ortho_lk.h"
#include "../src/vo_ccorr/ortho_zncc.h"
#include <opencv2/imgproc.hpp>
#include <cstdio>

/** @brief Проверить знак, дробную часть и перевод пикселей прямоугольной ROI.
 * @param motion Сдвиг текстуры по двум осям в ячейках карты.
 * @return true, если обе оценки достаточно близки к исходному сдвигу.
 */
static bool check_shift(cv::Point2d motion)
{
    cv::Mat a(64,96,CV_32F), b;
    cv::RNG rng(235);
    rng.fill(a,cv::RNG::UNIFORM,40.,210.);
    cv::GaussianBlur(a,a,{5,5},.9);
    cv::Matx23d t(1,0,motion.x,0,1,motion.y);
    cv::warpAffine(a,b,t,a.size(),cv::INTER_CUBIC);
    b+=8; // Независимая смена экспозиции не должна изображать перенос.
    cv::Rect roi(12,10,64,36);
    MaskedPhaseResult lk,zncc;
    if (!ortho_lk(a(roi),b(roi),30,20,lk) ||
        !ortho_zncc(a(roi),b(roi),30,20,zncc,.035)) return false;
    const cv::Point2d expected(30*motion.x,20*motion.y);
    printf("Expected %.2f %.2f, LK %.2f %.2f, ZNCC %.2f %.2f\n",
           expected.x,expected.y,lk.delta.x,lk.delta.y,zncc.delta.x,zncc.delta.y);
    return cv::norm(lk.delta-expected)<3 && cv::norm(zncc.delta-expected)<3;
}

/** @brief Проверить текстуру и отсутствие измерения на пустой поверхности.
 * @return 0 при успехе, 1 при ошибке инициализации, 2 при неверной оценке.
 */
int main()
{
    cv::setNumThreads(1);
    if (!ortho_lk_open()) return 1;
    cv::Mat flat(36,64,CV_8U,cv::Scalar(42));
    MaskedPhaseResult r;
    bool ok=!ortho_lk(flat,flat,1,1,r) && !ortho_zncc(flat,flat,1,1,r,.035);
    for (auto shift : {cv::Point2d(),cv::Point2d(1,-1),cv::Point2d(-.25,.3)})
        ok=check_shift(shift) && ok;
    ortho_lk_close();
    return ok ? 0 : 2;
}
