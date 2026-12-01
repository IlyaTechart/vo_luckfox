/** @file method_test.cpp
 * @brief Общий контроль направления, дробного переноса и отбраковки пустого изображения.
 */
#include <opencv2/imgproc.hpp>
#include <cstdio>
using Estimator = bool(const cv::Mat&,const cv::Mat&,const cv::Mat&,int,cv::Point2d&);
extern Estimator orb_motion,zncc_motion,ecc_motion,farneback_motion,dis_motion;

/** @brief Проверить все пятнадцать предустановок на независимой синтетической сцене.
 * @return 0 при получении правильного смещения с точностью 0,75 пикселя.
 */
int main()
{
    cv::setNumThreads(1);
    cv::RNG random(19331);
    cv::Mat a(180,320,CV_8U),detail(a.size(),CV_8U),coarse(24,40,CV_8U),b;
    random.fill(detail,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(detail,detail,{3,3},0.8);
    random.fill(coarse,cv::RNG::UNIFORM,0,255);
    cv::resize(coarse,a,a.size(),0,0,cv::INTER_CUBIC);
    cv::addWeighted(detail,.60,a,.40,0,a);
    cv::Mat valid(a.size(),CV_8U,cv::Scalar(255)),flat(a.size(),CV_8U,cv::Scalar(120));
    valid.colRange(0,8).setTo(0);
    for (auto fn : {orb_motion,zncc_motion,ecc_motion,farneback_motion,dis_motion}) {
        for (int v=0;v<3;++v) {
            cv::Point2d found;
            if (fn(flat,flat,valid,v,found)) return 1;
            for (auto shift : {cv::Point2d(),cv::Point2d(2.25,-1.75),cv::Point2d(-8,6.5)}) {
                cv::warpAffine(a,b,cv::Matx23d(1,0,shift.x,0,1,shift.y),a.size(),cv::INTER_LINEAR,cv::BORDER_REFLECT_101);
                b.convertTo(b,CV_8U,.95,8);
                if (!fn(a,b,valid,v,found) || cv::norm(shift-found)>.75) {
                    fprintf(stderr,"variant %d: expected %.2f %.2f, got %.2f %.2f\n",v,shift.x,shift.y,found.x,found.y);
                    return 2;
                }
            }
        }
    }
    return 0;
}
