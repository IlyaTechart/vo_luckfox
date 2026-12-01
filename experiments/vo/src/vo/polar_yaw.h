/** @file polar_yaw.h
 * @brief Остаточный угол камеры по фазе угловых гармоник концентрических колец текстуры.
 */
#pragma once
#include <opencv2/imgproc.hpp>
#include <cmath>

/** @brief Измерить остаток курса после компенсации IMU и переноса, на общей области двух кадров.
 * @param[in] a Предыдущая опора, CV_8U. @param[in] b Текущий выровненный кадр того же размера.
 * @param[in] delta Смещение текстуры от a к b в пикселях этих изображений.
 * @param[out] yaw Поправка курса камеры в радианах, положительная вокруг оптической оси.
 * @return true при выраженном пике близко к прогнозу и коррелированной текстуре.
 */
inline bool polar_yaw_residual(const cv::Mat &a,const cv::Mat &b,cv::Point2d delta,double &yaw)
{
    constexpr int angles=180;
    const int radius=int((std::min(a.cols-std::abs(delta.x),a.rows-std::abs(delta.y))-3)*0.5);
    if (radius<10) return false;
    cv::Point2d center((a.cols-1)*0.5,(a.rows-1)*0.5);
    cv::Mat mx(radius-3,angles,CV_32F),my(mx.size(),CV_32F);
    for (int j=0;j<angles;++j) {
        const double theta=j*(2*CV_PI/angles);
        const double c=cos(theta),s=sin(theta);
        for (int r=4;r<=radius;++r) {
            mx.at<float>(r-4,j)=float(center.x-delta.x/2+r*c);
            my.at<float>(r-4,j)=float(center.y-delta.y/2+r*s);
        }
    }
    cv::Mat p,q;
    cv::remap(a,p,mx,my,cv::INTER_LINEAR);
    mx+=delta.x; my+=delta.y;
    cv::remap(b,q,mx,my,cv::INTER_LINEAR);
    p.convertTo(p,CV_32F); q.convertTo(q,CV_32F);
    // Постоянная яркость каждого кольца не несёт информации о повороте.
    for (int r=0;r<p.rows;++r) {
        p.row(r)-=cv::mean(p.row(r))[0];
        q.row(r)-=cv::mean(q.row(r))[0];
    }
    const double energy=sqrt(p.dot(p)*q.dot(q));
    if (energy < p.total()*4 || p.dot(q)/energy < 0.65) return false;
    cv::Mat fp,fq,cross,sum;
    cv::dft(p,fp,cv::DFT_ROWS|cv::DFT_COMPLEX_OUTPUT);
    cv::dft(q,fq,cv::DFT_ROWS|cv::DFT_COMPLEX_OUTPUT);
    cv::mulSpectrums(fq,fp,cross,cv::DFT_ROWS,true);
    cv::reduce(cross,sum,0,cv::REDUCE_SUM);
    // Регуляризация ограничивает усиление шума при малой энергии гармоники.
    const double floor=energy*0.03;
    for (int j=0;j<angles;++j) {
        auto &z=sum.at<cv::Vec2f>(0,j);
        z*=1.0/(std::hypot(z[0],z[1])+floor);
    }
    cv::Mat corr;
    cv::dft(sum,corr,cv::DFT_INVERSE|cv::DFT_REAL_OUTPUT|cv::DFT_SCALE);
    cv::Point peak;
    double value;
    cv::minMaxLoc(corr,nullptr,&value,nullptr,&peak);
    int bin=peak.x>angles/2 ? peak.x-angles : peak.x;
    if (std::abs(bin)>2 || value<=0) return false;
    double rival=0;
    for (int j=5;j<angles-4;++j) rival=std::max(rival,double(corr.at<float>((peak.x+j)%angles)));
    if (value<1.5*rival) return false;
    const double left=corr.at<float>((peak.x+angles-1)%angles), right=corr.at<float>((peak.x+1)%angles);
    const double curvature=2*value-left-right;
    if (curvature<=0) return false;
    const double shift=bin+0.5*(right-left)/curvature;
    yaw=-shift*(2*CV_PI/angles);
    return std::abs(yaw)<=4*CV_PI/180;
}
