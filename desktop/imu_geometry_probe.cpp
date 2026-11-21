/** @file imu_geometry_probe.cpp
 * @brief Проверка общей фазы и проекции лучей на плоскую землю на ПК.
 * Сборка: cmake --build desktop/build --target imu_geometry_probe.
 * Запуск: desktop/build/imu_geometry_probe output.csv (существующий CSV перезаписывается).
 * Метры заданы независимо от оценщика; истинный сдвиг получен проекцией луча на землю.
 */
#include <opencv2/opencv.hpp>
#include <stdio.h>
#include <math.h>
#include "phase_masked.h"
/** @brief Ориентация камеры. @param r,p,y крен, тангаж, курс в радианах @return Rz Ry Rx. */
static cv::Matx33d rot(double r,double p,double y){return cv::Matx33d(cos(y),-sin(y),0,sin(y),cos(y),0,0,0,1)*cv::Matx33d(cos(p),0,sin(p),0,1,0,-sin(p),0,cos(p))*cv::Matx33d(1,0,0,0,cos(r),-sin(r),0,sin(r),cos(r));}
/** @brief Точное перемещение через пересечение двух лучей с землёй.
 * @param d сдвиг текстуры в центре @param R ориентация предыдущего кадра
 * @param f фокус в px @param h высота в м @return перемещение камеры в м. */
static cv::Point2d ground(cv::Point2d d,cv::Matx33d R,double f,double h){cv::Vec3d a=R*cv::Vec3d(0,0,1),b=R*cv::Vec3d(d.x/f,d.y/f,1);return {h*(a[0]/a[2]-b[0]/b[2]),h*(a[1]/a[2]-b[1]/b[2])};}
/** @brief Контролируемые сценарии, по 120 пар, три независимых рисунка.
 * @param argc число аргументов @param argv путь выходного CSV @return код завершения. */
int main(int argc,char**argv){
 if(argc!=2)return 1;cv::setNumThreads(1);FILE*out=fopen(argv[1],"w");if(!out)return 2;
 fprintf(out,"seed,width,scenario,frame,accepted,response,truth_dx,truth_dy,phase_dx,phase_dy,exact_phase_dx,exact_phase_dy,oracle_approx_dx,oracle_approx_dy,oracle_exact_error\n");
 const char*names[]={"still","roll_only","pitch_only","yaw_only","combined_rotation","translation_level","translation_tilt20","translation_variable_tilt","wrong_roll_sign","imu_lag_1_frame","focal_plus10pct"};
 double f=960/(2*tan(20.6*CV_PI/360)),h=3,ppm=250;cv::Matx33d Kinv(1/f,0,-480/f,0,1/f,-270/f,0,0,1);
 for(int seed=1;seed<=3;seed++){
 cv::Mat map(2400,2400,CV_8U);cv::RNG rng(seed);rng.fill(map,cv::RNG::UNIFORM,0,255);cv::GaussianBlur(map,map,cv::Size(),2);
 for(int i=0;i<1200;i++){cv::Point c(rng.uniform(0,2400),rng.uniform(0,2400));cv::circle(map,c,rng.uniform(3,40),cv::Scalar(rng.uniform(20,235)),-1);}
 for(int width:{64,128})for(int scenario=0;scenario<11;scenario++){
 MaskedPhaseState state;masked_phase_init(state,width,.2,.5,.2,0);cv::Matx33d prevR;cv::Point2d prevC;double prevYaw=0,oldr=0,oldp=0,oldy=0;
 for(int i=0;i<=120;i++){
 double t=i/30.,r=0,p=0,y=0;cv::Point2d C(0,0);
 if(scenario==1)r=20*sin(t)*CV_PI/180;
 if(scenario==2)p=20*sin(t)*CV_PI/180;
 if(scenario==3)y=30*sin(t)*CV_PI/180;
 if(scenario==4||scenario>=7){r=15*sin(t)*CV_PI/180;p=10*sin(1.3*t)*CV_PI/180;y=20*sin(.7*t)*CV_PI/180;}
 if(scenario>=5&&scenario<=7)C={.1*t,.04*t};
 if(scenario==6){r=20*CV_PI/180;p=10*CV_PI/180;y=25*CV_PI/180;}
 cv::Matx33d R=rot(r,p,y),M(ppm*h,0,1200+ppm*C.x,0,ppm*h,1200+ppm*C.y,0,0,1);
 cv::Mat frame;cv::warpPerspective(map,frame,cv::Mat(M*R*Kinv),cv::Size(960,540),cv::INTER_LINEAR|cv::WARP_INVERSE_MAP,cv::BORDER_CONSTANT);
 double ar=r,ap=p,ay=y;if(scenario==8)ar=-r;if(scenario==9){ar=oldr;ap=oldp;ay=oldy;}
 MaskedPhaseResult q;masked_phase_update(state,frame,f*(scenario==10?1.1:1),1,ar,ap,ay,q);
 if(i){
 cv::Point2d truth=C-prevC;double c=cos(prevYaw),s=sin(prevYaw);
 cv::Point2d measured(-c*q.delta.x+s*q.delta.y,-s*q.delta.x-c*q.delta.y);measured*=h/f;
 cv::Point2d corrected=ground(q.delta,prevR,f,h);
 cv::Vec3d ray=prevR*cv::Vec3d(0,0,1);cv::Vec3d world(ray[0]*h/ray[2]-truth.x,ray[1]*h/ray[2]-truth.y,h);
 cv::Vec3d camera=prevR.t()*world;cv::Point2d oracle(f*camera[0]/camera[2],f*camera[1]/camera[2]);
 cv::Point2d approx(-c*oracle.x+s*oracle.y,-s*oracle.x-c*oracle.y);approx*=h/f;
 fprintf(out,"%d,%d,%s,%d,%d,%.6f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.12g\n",seed,width,names[scenario],i,q.accepted,q.response,truth.x,truth.y,measured.x,measured.y,corrected.x,corrected.y,approx.x,approx.y,cv::norm(ground(oracle,prevR,f,h)-truth));
 }
 prevR=R;prevC=C;prevYaw=y;oldr=r;oldp=p;oldy=y;
 }
 }
 }
 fclose(out);return 0;
}
