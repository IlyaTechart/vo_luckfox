/** @file phase_frame_probe.cpp
 * @brief Независимая диагностика извлечённых кадров: фаза VO и поиск одинаковых участков изображения.
 * Сборка: g++ -O2 -std=c++17 tools/phase_frame_probe.cpp src/vo/phase_masked.cpp -Isrc/vo
 * $(pkg-config --cflags --libs opencv4) -o /tmp/phase_frame_probe
 * Запуск: phase_frame_probe ПАПКА_PNG ПАПКА_РЕЗУЛЬТАТА ПЕРВЫЙ_НОМЕР [КАДР_ДЛЯ_РИСОВАНИЯ].
 * Вход: 000001.png... и meta.csv из покадрового разбора Web. Код vo не меняется.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <fstream>
#include <sstream>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>
#include "phase_masked.h"

/** @brief Прочитать числа CSV; пустое поле означает неизвестное значение.
 * @param line строка @return значения колонок. */
static std::vector<double> numbers(const std::string &line)
{
    std::stringstream in(line); std::string v; std::vector<double> result;
    while (std::getline(in,v,',')) result.push_back(v.empty()||v=="None"?NAN:atof(v.c_str()));
    return result;
}

/** @brief Медиана выборки. @param v числа @return медиана или NaN. */
static double median(std::vector<double> v)
{
    if (v.empty()) return NAN;
    std::sort(v.begin(),v.end()); return v[v.size()/2];
}

/** @brief Ориентация камеры. @param a метаданные t,roll,yaw,pitch @return Rz Ry Rx. */
static cv::Matx33d rotation(const std::vector<double> &a)
{
    double r=a[1]*CV_PI/180,p=a[3]*CV_PI/180,y=a[2]*CV_PI/180;
    return cv::Matx33d(cos(y),-sin(y),0,sin(y),cos(y),0,0,0,1)*
        cv::Matx33d(cos(p),0,sin(p),0,1,0,-sin(p),0,cos(p))*
        cv::Matx33d(1,0,0,0,cos(r),-sin(r),0,sin(r),cos(r));
}

/** @brief Поиск девяти участков без FFT: сравнение рисунка яркости с нормировкой контраста.
 * @param previous предыдущий кадр @param current текущий, выровненный по IMU
 * @param[out] shift медианный сдвиг @param[out] score медианная корреляция
 * @param[out] spread медианное отклонение сдвигов @return число согласных участков с score>=0,6. */
static int patch_motion(const cv::Mat &previous,const cv::Mat &current,cv::Point2d &shift,double &score,double &spread)
{
    std::vector<double> xs,ys,scores;
    const int half=40,search=160;
    for (int iy=1;iy<=3;iy++) for(int ix=1;ix<=3;ix++) {
        int x=previous.cols*ix/4,y=previous.rows*iy/4;
        cv::Rect patch(x-half,y-half,2*half,2*half);
        cv::Rect area(x-half-search,y-half-search,2*(half+search),2*(half+search));
        area &= cv::Rect(0,0,current.cols,current.rows);
        cv::Mat result;
        cv::matchTemplate(current(area),previous(patch),result,cv::TM_CCOEFF_NORMED);
        double best;cv::Point pos;cv::minMaxLoc(result,NULL,&best,NULL,&pos);
        if(best>=.6) { xs.push_back(pos.x+area.x-patch.x);ys.push_back(pos.y+area.y-patch.y);scores.push_back(best); }
    }
    shift={median(xs),median(ys)}; score=median(scores);
    std::vector<double> errors;
    for(size_t i=0;i<xs.size();i++) errors.push_back(hypot(xs[i]-shift.x,ys[i]-shift.y));
    spread=median(errors);
    return std::count_if(errors.begin(),errors.end(),[](double e){return e<=8;});
}

/** @brief Поместить изображение с подписью в диагностическую таблицу.
 * @param canvas таблица @param image изображение @param x,y ячейка @param title подпись. */
static void panel(cv::Mat &canvas,const cv::Mat &image,int x,int y,const std::string &title)
{
    if(image.empty()) return;
    cv::Mat small,color;cv::resize(image,small,cv::Size(480,270),0,0,cv::INTER_NEAREST);
    if(small.channels()==1) cv::cvtColor(small,color,cv::COLOR_GRAY2BGR); else color=small;
    color.copyTo(canvas(cv::Rect(x*480,y*300+30,480,270)));
    cv::putText(canvas,title,cv::Point(x*480+6,y*300+20),cv::FONT_HERSHEY_SIMPLEX,.5,cv::Scalar(230,230,230),1);
}

/** @brief Выполнить диагностику пар кадров. @param argc число аргументов @param argv пути/номер @return код завершения. */
int main(int argc,char **argv)
{
    if(argc<4) return 1;
    cv::setNumThreads(1);
    std::string input=argv[1],output=argv[2]; int first=atoi(argv[3]), chosen=argc>4?atoi(argv[4]):-1;
    std::ifstream meta(input+"/meta.csv");std::string line;std::getline(meta,line);
    FILE *out=fopen((output+"/pairs.csv").c_str(),"w");if(!out||!meta) return 2;
    fprintf(out,"frame,t,dt,height,roll,pitch,yaw,mad_pixels,exact_repeat,ncc_dx,ncc_dy,ncc_score,ncc_spread,ncc_agree,raw_ncc_dx,raw_ncc_dy,raw_ncc_score,raw_ncc_spread,raw_ncc_agree,blur_dx,blur_dy,blur_score,blur_spread,blur_agree");
    const char *names[]={"imu64","imu128","raw64","tilt64","yaw64"};
    MaskedPhaseState state[5];
    for(int j=0;j<5;j++) {
        masked_phase_init(state[j],j==1?128:64,.2,.5,.2,0);
        fprintf(out,",%s_dx,%s_dy,%s_response,%s_psr,%s_overlap,%s_ok",names[j],names[j],names[j],names[j],names[j],names[j]);
    }
    fputc('\n',out);
    cv::Mat previous;std::vector<double> prev_meta;int n=0;
    while(std::getline(meta,line)) {
        std::vector<double> a=numbers(line);if(a.size()<5) return 3;
        char name[80];snprintf(name,sizeof(name),"/%06d.png",++n);
        cv::Mat gray=cv::imread(input+name,cv::IMREAD_GRAYSCALE);if(gray.empty()) return 4;
        int frame=first+n-1; double f=gray.cols/(2*tan(20.6*CV_PI/360));
        MaskedPhaseResult result[5];
        bool debug=frame==chosen || frame==first+1 || frame==first+60 || frame==first+120 || frame==first+180;
        for(int j=0;j<5;j++) {
            bool valid=j!=2 && std::isfinite(a[1]) && std::isfinite(a[2]) && std::isfinite(a[3]);
            masked_phase_update(state[j],gray,f,valid,j==4?0:a[1]*CV_PI/180,j==4?0:a[3]*CV_PI/180,
                                j==3?0:a[2]*CV_PI/180,result[j],debug && j==0);
        }
        if(!previous.empty()) {
            cv::Mat aligned, difference;
            cv::Matx33d K(f,0,gray.cols/2.,0,f,gray.rows/2.,0,0,1);
            cv::Matx33d W=K*rotation(prev_meta).inv()*rotation(a)*K.inv();
            cv::warpPerspective(gray,aligned,cv::Mat(W),gray.size());
            cv::absdiff(gray,previous,difference);double mad=cv::mean(difference)[0];
            cv::Point2d shift;double score,spread;
            int agree=patch_motion(previous,aligned,shift,score,spread);
            cv::Point2d raw_shift;double raw_score,raw_spread;
            int raw_agree=patch_motion(previous,gray,raw_shift,raw_score,raw_spread);
            // Убираем мелкий неподвижный шум, чтобы отдельно сравнить крупный рисунок земли.
            cv::Mat smooth_previous,smooth_aligned;
            cv::GaussianBlur(previous,smooth_previous,cv::Size(),4);
            cv::GaussianBlur(aligned,smooth_aligned,cv::Size(),4);
            cv::Point2d blur_shift;double blur_score,blur_spread;
            int blur_agree=patch_motion(smooth_previous,smooth_aligned,blur_shift,blur_score,blur_spread);
            fprintf(out,"%d,%.6f,%.6f,%.3f,%.4f,%.4f,%.4f,%.5f,%d,%.3f,%.3f,%.4f,%.4f,%d",
                frame,a[0],a[0]-prev_meta[0],a[4]+.3,a[1],a[3],a[2],mad,cv::countNonZero(difference)==0,
                shift.x,shift.y,score,spread,agree);
            fprintf(out,",%.3f,%.3f,%.4f,%.4f,%d",raw_shift.x,raw_shift.y,raw_score,raw_spread,raw_agree);
            fprintf(out,",%.3f,%.3f,%.4f,%.4f,%d",blur_shift.x,blur_shift.y,blur_score,blur_spread,blur_agree);
            for(auto &r:result) fprintf(out,",%.4f,%.4f,%.5f,%.4f,%.4f,%d",r.delta.x,r.delta.y,r.response,r.psr,r.overlap,r.accepted);
            fputc('\n',out);
            if(debug) {
                cv::Mat canvas(900,1440,CV_8UC3,cv::Scalar(20,20,20));
                panel(canvas,previous,0,0,cv::format("Frame %d",frame-1));
                panel(canvas,gray,1,0,cv::format("Frame %d",frame));
                panel(canvas,aligned,2,0,"Current aligned by recorded IMU");
                panel(canvas,result[0].previous,0,1,"Phase64 previous");
                panel(canvas,result[0].aligned,1,1,"Phase64 aligned");
                panel(canvas,result[0].peak,2,1,"Phase64 correlation peak");
                cv::Mat adjusted,overlay;
                cv::warpAffine(aligned,adjusted,cv::Mat(cv::Matx23d(1,0,-result[0].delta.x,0,1,-result[0].delta.y)),gray.size());
                cv::addWeighted(previous,.5,adjusted,.5,0,overlay);
                panel(canvas,overlay,0,2,cv::format("Phase64 d=(%.1f,%.1f) R=%.3f",result[0].delta.x,result[0].delta.y,result[0].response));
                if (std::isfinite(blur_shift.x) && std::isfinite(blur_shift.y)) {
                    cv::warpAffine(aligned,adjusted,cv::Mat(cv::Matx23d(1,0,-blur_shift.x,0,1,-blur_shift.y)),gray.size());
                    cv::addWeighted(previous,.5,adjusted,.5,0,overlay);
                } else overlay=cv::Mat(gray.size(),CV_8U,cv::Scalar(0));
                panel(canvas,overlay,1,2,cv::format("Blur patch d=(%.1f,%.1f) agree=%d",blur_shift.x,blur_shift.y,blur_agree));
                panel(canvas,difference,2,2,cv::format("Raw abs diff mean %.2f",mad));
                cv::imwrite(output+cv::format("/pair_%06d.png",frame),canvas);
            }
        }
        gray.copyTo(previous);prev_meta=a;
    }
    fclose(out);return n>=2?0:5;
}
