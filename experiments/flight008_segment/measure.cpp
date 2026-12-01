/** @file measure.cpp
 * @brief Измеряет визуальный перенос на участке 008 в осях восток/север.
 * GPS не входит в данные, доступные этому процессу.
 */
#include "board_timing.h"
#include "phase_masked.h"
#include "sensor_filter.h"
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <cstdio>
#include <cmath>

/** @brief Поворот камеры в оси восток, юг, вниз при монтаже верхом кадра к носу.
 * @param[in] a Крен, тангаж, курс FRD в радианах.
 * @return Ортогональная матрица camera → world.
 */
static cv::Matx33d orientation(const ImuSample &a) {
    const double c=cos(a.yaw),s=sin(a.yaw),v=cos(a.roll),w=sin(a.roll),p=cos(a.pitch),q=sin(a.pitch);
    // После замены базиса крен вокруг -Y камеры, тангаж вокруг +X.
    return cv::Matx33d(c,-s,0,s,c,0,0,0,1)*cv::Matx33d(1,0,0,0,p,-q,0,q,p)
        * cv::Matx33d(v,0,-w,0,1,0,w,0,v);
}

/** @brief Читает полноразмерные Y-кадры из stdin, имитирует очередь платы, пишет шаг на метр высоты.
 * @param[in] argc Число аргументов. @param[in] argv Метаданные, выходной CSV, фокус в пикселях, флаг подсказки скорости.
 * @return 0 после окончания обоих потоков.
 */
int main(int argc,char **argv) {
    if(argc!=5) return 1;
    cv::setNumThreads(1);
    const double focal=std::stod(argv[3]),rad=CV_PI/180;
    std::ifstream meta(argv[1]); std::ofstream out(argv[2]);
    if(!meta||!out) return 2;
    out.precision(12);
    out<<"index,t,mode,de_per_m,dn_per_m,cos_tilt,work_ms,latency_ms\n";
    cv::Mat gray(1080,1920,CV_8U);
    BoardTiming budget; MaskedPhaseState phase; TiltFilter filter;
    masked_phase_init(phase,64,0.20,0.50,0.20,0);
    const bool use_hint=std::stoi(argv[4])!=0;
    cv::Point2d velocity;
    double prior_time=NAN,last_ok=-1;
    std::string line;
    while(std::getline(meta,line)) {
        int id; double t,roll,pitch,yaw,prep;
        if(sscanf(line.c_str(),"%d,%lf,%lf,%lf,%lf,%lf",&id,&t,&roll,&pitch,&yaw,&prep)!=6
            || fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 3;
        if(!budget.accepts(t*1000,4)) {
            out<<id<<','<<t<<",DROP,0,0,nan,0,0\n"; continue;
        }
        auto angles=filter.update({1,roll*rad,pitch*rad,yaw*rad},t,20);
        auto r=orientation(angles),prior=phase.previous_r;
        // Передаём ту же матрицу через интерфейс ZYX, принятый в библиотеке.
        const double dt=t-prior_time;
        cv::Point2d hint;
        if(use_hint && last_ok>=0 && t-last_ok<=0.35 && dt>0) {
            const cv::Vec3d axis=prior*cv::Vec3d(0,0,1);
            const cv::Vec3d terrain(axis[0]/axis[2]-velocity.x*dt,axis[1]/axis[2]+velocity.y*dt,1);
            const cv::Vec3d ray=prior.t()*terrain;
            if(ray[2]>0) hint={focal*ray[0]/ray[2],focal*ray[1]/ray[2]};
            if(std::abs(hint.x)>gray.cols*.48 || std::abs(hint.y)>gray.rows*.48) hint={};
        }
        MaskedPhaseResult m;
        masked_phase_update(phase,gray,focal,1,atan2(r(2,1),r(2,2)),-asin(r(2,0)),atan2(r(1,0),r(0,0)),m,0,hint);
        double de=0,dn=0;
        if(m.accepted) {
            // Разность пересечений двух лучей с горизонтальной поверхностью.
            const cv::Vec3d a=prior*cv::Vec3d(0,0,1);
            const cv::Vec3d b=prior*cv::Vec3d(m.delta.x/focal,m.delta.y/focal,1);
            if(a[2]<=0 || b[2]<=0) return 4;
            de=a[0]/a[2]-b[0]/b[2]; dn=b[1]/b[2]-a[1]/a[2];
        }
        if(m.accepted && dt>0) {
            const cv::Point2d observed(de/dt,dn/dt);
            const double retain=(t-last_ok<0.35)?std::exp(-dt/0.08):0;
            velocity=velocity*retain+observed*(1-retain);
            last_ok=t;
        }
        prior_time=t;
        const double work=prep+board_tracker_ms(budget.processed,true,true,1920,1080,64);
        const double latency=budget.finish(t*1000,work);
        out<<id<<','<<t<<','<<(!m.ready?"INIT":m.accepted?"OK":"LOST")<<','<<de<<','<<dn<<','<<r(2,2)<<','<<work<<','<<latency<<'\n';
    }
    out.flush();
    return meta.eof() && out.good() && getchar()==EOF && !ferror(stdin)?0:5;
}
