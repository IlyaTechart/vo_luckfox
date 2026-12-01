/** @file prepare.cpp
 * @brief Подготовка общего набора соседних кадров, выровненных по IMU, для автономного стенда.
 */
#include "laser_spot.h"
#include "sensor_filter.h"
#include <cstdio>
#include <fstream>
#include <string>

/** @brief Матрица относительной геометрии в соглашении штатной ФК.
 * @param[in] a Ориентация камеры в радианах. @return Rz(yaw) Ry(pitch) Rx(roll).
 */
static cv::Matx33d orientation(const ImuSample &a)
{
    const double c=cos(a.yaw),s=sin(a.yaw), p=cos(a.pitch),q=sin(a.pitch), r=cos(a.roll),v=sin(a.roll);
    return cv::Matx33d(c,-s,0,s,c,0,0,0,1)*cv::Matx33d(p,0,q,0,1,0,-q,0,p)*cv::Matx33d(1,0,0,0,r,-v,0,v,r);
}

/** @brief Читает кадры 1920×1080 из stdin и пишет пары, маски и покадровые метаданные.
 * @param[in] argc Число аргументов. @param[in] argv Исходный CSV, временный бинарный файл, метаданные,
 * горизонтальный угол обзора в градусах, постоянная фильтра в мс.
 * @return 0 при совпадающем числе кадров и строк.
 */
int main(int argc,char **argv)
{
    if (argc!=6) return 1;
    cv::setNumThreads(1);
    cv::Mat full(1080,1920,CV_8U), previous, previous_valid;
    const cv::Size size(320,180);
    const double focal=size.width/(2*tan(std::stod(argv[4])*CV_PI/360));
    const cv::Matx33d K(focal,0,160,0,focal,90,0,0,1);
    const double tau=std::stod(argv[5]);
    std::ifstream meta(argv[1]);
    std::ofstream cache(argv[2],std::ios::binary);
    FILE *out=fopen(argv[3],"w");
    if (!meta || !cache || !out) return 2;
    std::string line;
    TiltFilter tilt;
    cv::Matx33d prior_r;
    double last_time=NAN, last_raw=NAN, heading=0;
    while (std::getline(meta,line)) {
        int frame;
        double t,roll,pitch,raw,height,scale;
        if (sscanf(line.c_str(),"%d,%lf,%lf,%lf,%lf,%lf,%lf",&frame,&t,&roll,&pitch,&raw,&height,&scale)!=7
            || fread(full.data,1,full.total(),stdin)!=full.total()) return 3;
        if (!std::isfinite(t+roll+pitch+raw+height+scale) || t<=last_time) return 4;
        const int64 start=cv::getTickCount();
        const bool init=previous.empty() || t-last_time>0.2;
        const double prior_heading=heading;
        if (init) tilt=TiltFilter{};
        else heading+=std::remainder(raw-last_raw,360.0)*CV_PI/180;
        const auto angles=tilt.update({1,roll*CV_PI/180,pitch*CV_PI/180,heading},t,tau);
        const auto r=orientation(angles);
        cv::Mat small, valid(size,CV_8U,cv::Scalar(255)), aligned, mask;
        cv::resize(full,small,size,0,0,cv::INTER_AREA);
        cv::Rect spot=m01_spot(full);
        if (!spot.empty()) {
            cv::Rect cell(cv::Point(spot.x/6,spot.y/6),cv::Point((spot.br().x+5)/6,(spot.br().y+5)/6));
            valid(cell).setTo(0);
            // Интерполяция исключённого блика защищает методы с плотным полем на всей картинке.
            for (int y=cell.y;y<cell.br().y;++y) {
                uchar *row=small.ptr<uchar>(y);
                const int left=row[std::max(0,cell.x-1)],right=row[std::min(size.width-1,cell.br().x)];
                for (int x=cell.x;x<cell.br().x;++x)
                    row[x]=uchar(left+(right-left)*(x-cell.x+1)/(cell.width+1));
            }
        }
        if (init) {
            previous=small;
            aligned=small;
            mask=cv::Mat::zeros(size,CV_8U);
        } else {
            const auto warp=K*prior_r.t()*r*K.inv();
            cv::warpPerspective(small,aligned,warp,size,cv::INTER_LINEAR,cv::BORDER_REPLICATE);
            cv::warpPerspective(valid,mask,warp,size,cv::INTER_NEAREST,cv::BORDER_CONSTANT);
            cv::bitwise_and(mask,previous_valid,mask);
            cv::erode(mask,mask,cv::Mat());
        }
        const double ms=(cv::getTickCount()-start)*1000./cv::getTickFrequency();
        for (const cv::Mat &m : {previous,aligned,mask})
            cache.write(reinterpret_cast<const char*>(m.data),m.total());
        fprintf(out,"%d,%.9f,%d,%.12f,%.12f,%.12f,%.6f\n",frame,t,int(init),prior_heading,heading,scale/focal,ms);
        previous=small; previous_valid=valid; prior_r=r; last_time=t; last_raw=raw;
    }
    cache.close();
    return meta.eof() && cache && fclose(out)==0 && getchar()==EOF && !ferror(stdin) ? 0:5;
}
