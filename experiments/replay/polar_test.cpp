/** @file polar_test.cpp
 * @brief Контроль знака, переноса и отбраковки однотонной сцены для полярной оценки.
 */
#include "polar_yaw.h"
#include <cstdio>

/** @brief Применить известные движения к воспроизводимой текстуре. @return 0 при точности лучше 1° (половина углового отсчёта). */
int main()
{
    cv::Mat a(36,64,CV_8U), b;
    cv::RNG random(101);
    random.fill(a,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(a,a,{3,3},0.8);
    for (double deg : {-3.,0.,3.}) {
        cv::Point2d shift(2,-1);
        cv::Mat transform=cv::getRotationMatrix2D({31.5f,17.5f},deg,1);
        transform.at<double>(0,2)+=shift.x; transform.at<double>(1,2)+=shift.y;
        cv::warpAffine(a,b,transform,a.size(),cv::INTER_LINEAR);
        double yaw=0;
        bool ok=polar_yaw_residual(a,b,shift,yaw);
        printf("input %.2f, estimated %.2f, accepted %d\n",deg,yaw*180/CV_PI,ok);
        if (!ok || std::abs(yaw*180/CV_PI-deg)>1.0) return 1;
    }
    a.setTo(100);
    double yaw=0;
    return polar_yaw_residual(a,a,{},yaw)?2:0;
}
