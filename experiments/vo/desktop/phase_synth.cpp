/**
 * @file phase_synth.cpp
 * @brief Сравнение фазовой корреляции на синтетических парах кадров с известным движением.
 *
 * Запуск: phase_synth СНИМОК ВЫХОД.csv ШИРИНА КАДРЫ СЦЕНАРИЙ ЗЕРНО.
 * Метод absolute повторяет текущее абсолютное выравнивание по IMU, relative использует поворот
 * между соседними кадрами, relative_mask дополнительно отбрасывает заполненные границы.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "synth.h"

struct Measurement {
    cv::Point2d delta;       ///< Сдвиг картинки, пикселей полного кадра.
    double response = 0;     ///< Отклик cv::phaseCorrelate.
    double overlap = 0;      ///< Доля настоящих пикселей во всей уменьшенной паре.
    double crop = 0;         ///< Доля кадра в прямоугольнике без искусственных границ.
    double psr = 0;          ///< Превышение главного пика над средним боковым фоном в σ.
    double ms = 0;           ///< Время подготовки и корреляции на ПК.
    cv::Point2d integer_delta; ///< Целый пик обратного преобразования, пикселей полного кадра.
    cv::Point2d opencv_delta;  ///< Подпиксельный результат cv::phaseCorrelate для сравнения.
    int roi_w = 0, roi_h = 0;  ///< Размер области, для которой вызвана корреляция.
};

/** @brief Матрица ориентации камеры в порядке курс → тангаж → крен.
 * @param roll крен, рад @param pitch тангаж, рад @param yaw курс, рад @return матрица поворота 3×3. */
static cv::Matx33d rotation(double roll, double pitch, double yaw)
{
    double cr=cos(roll), sr=sin(roll), cp=cos(pitch), sp=sin(pitch), cy=cos(yaw), sy=sin(yaw);
    return cv::Matx33d(cy,-sy,0,sy,cy,0,0,0,1) *
        cv::Matx33d(cp,0,sp,0,1,0,-sp,0,cp) * cv::Matx33d(1,0,0,0,cr,-sr,0,sr,cr);
}

/** @brief Матрица ориентации по истинному положению синтетической камеры.
 * @param p истинное положение @return матрица поворота 3×3. */
static cv::Matx33d truth_rotation(const SynthPose &p)
{
    return rotation(p.roll,p.pitch,p.psi);
}

/** @brief Истинный остаточный сдвиг в центре после поворотного выравнивания.
 * @param rotation_warp поворот current → previous @param true_warp полная гомография current → previous
 * @param center центр кадра @return сдвиг настоящей текстуры в центре. */
static cv::Point2d expected_delta(const cv::Matx33d &rotation_warp, const cv::Matx33d &true_warp,
                                  cv::Point2d center)
{
    cv::Vec3d raw = rotation_warp.inv() * cv::Vec3d(center.x,center.y,1);
    raw /= raw[2];
    cv::Vec3d moved = true_warp * raw;
    moved /= moved[2];
    return cv::Point2d(moved[0]-center.x,moved[1]-center.y);
}

/** @brief Наибольший прямоугольник, целиком лежащий в ненулевой маске.
 * @param mask одноканальная маска CV_8U @return прямоугольник или пустой Rect, если настоящих пикселей нет. */
static cv::Rect largest_valid_rect(const cv::Mat &mask)
{
    int w=mask.cols, h=mask.rows, best_area=0;
    cv::Rect best;
    std::vector<int> heights(w,0), stack(w+1), left(w+1);
    for (int r=0;r<h;r++) {
        for (int c=0;c<w;c++) heights[c] = mask.at<uchar>(r,c) ? heights[c]+1 : 0;
        int top=0;
        for (int c=0;c<=w;c++) {
            int height = c<w ? heights[c] : 0;
            int begin = c;
            while (top>0 && heights[stack[top-1]]>=height) {
                int col=stack[--top], area=heights[col]*(c-left[top]);
                if (area>best_area) {
                    best_area=area;
                    best=cv::Rect(left[top],r-heights[col]+1,c-left[top],heights[col]);
                }
                begin=left[top];
            }
            stack[top]=c;
            left[top]=begin;
            top++;
        }
    }
    return best;
}

/** @brief Оценить форму, целое положение и подпиксельную вершину главного пика.
 * @param a первый кадр CV_32F @param b второй кадр CV_32F @param[out] integer целый пик
 * @param[out] subpixel вершина параболы @return отношение пика к боковому фону в σ. */
static double peak_psr(const cv::Mat &a, const cv::Mat &b, cv::Point2d &integer, cv::Point2d &subpixel)
{
    cv::Mat fa,fb,spectrum;
    cv::dft(a,fa,cv::DFT_COMPLEX_OUTPUT);
    cv::dft(b,fb,cv::DFT_COMPLEX_OUTPUT);
    cv::mulSpectrums(fa,fb,spectrum,0,true);
    cv::Mat planes[2];
    cv::split(spectrum,planes);
    cv::Mat magnitude;
    cv::magnitude(planes[0],planes[1],magnitude);
    planes[0]/=magnitude+1e-9;
    planes[1]/=magnitude+1e-9;
    cv::merge(planes,2,spectrum);
    cv::dft(spectrum,spectrum,cv::DFT_INVERSE|cv::DFT_REAL_OUTPUT|cv::DFT_SCALE);
    double peak=0;
    cv::Point where;
    cv::minMaxLoc(spectrum,NULL,&peak,NULL,&where);
    integer=cv::Point2d(where.x>spectrum.cols/2 ? where.x-spectrum.cols : where.x,
                        where.y>spectrum.rows/2 ? where.y-spectrum.rows : where.y);
    subpixel=integer;
    auto value = [&](int x, int y) {
        x=(x%spectrum.cols+spectrum.cols)%spectrum.cols;
        y=(y%spectrum.rows+spectrum.rows)%spectrum.rows;
        return spectrum.at<float>(y,x);
    };
    for (int axis=0;axis<2;axis++) {
        double left=axis ? value(where.x,where.y-1) : value(where.x-1,where.y);
        double right=axis ? value(where.x,where.y+1) : value(where.x+1,where.y);
        double denominator=2*(left-2*peak+right);
        double offset=fabs(denominator)>1e-12 ? (left-right)/denominator : 0;
        offset=std::max(-0.5,std::min(0.5,offset));
        if (axis) subpixel.y+=offset; else subpixel.x+=offset;
    }
    cv::Mat background(spectrum.size(),CV_8U,cv::Scalar(255));
    cv::circle(background,where,5,cv::Scalar(0),-1);
    cv::Scalar mean,dev;
    cv::meanStdDev(spectrum,mean,dev,background);
    return dev[0]>1e-12 ? (peak-mean[0])/dev[0] : 0;
}

/** @brief Найти сдвиг и форму пика по двум одинаковым серым изображениям CV_32F.
 * @param a предыдущий кадр @param b текущий кадр @param scale пикселей полного кадра на пиксель копии
 * @param[out] m измеренный сдвиг, response, PSR и диагностика. */
static void correlate(const cv::Mat &a, const cv::Mat &b, double scale, Measurement &m)
{
    if (a.cols<8 || a.rows<8) return;
    m.roi_w=a.cols; m.roi_h=a.rows;
    cv::Mat window,aw,bw;
    cv::createHanningWindow(window,a.size(),CV_32F);
    cv::multiply(a,window,aw);
    cv::multiply(b,window,bw);
    m.opencv_delta=cv::phaseCorrelate(aw,bw,cv::noArray(),&m.response)*scale;
    cv::Point2d subpixel;
    m.psr=peak_psr(aw,bw,m.integer_delta,subpixel);
    m.delta=-subpixel*scale;
    m.integer_delta=-m.integer_delta*scale;
}

/** @brief Уменьшить серый кадр и перевести его в CV_32F.
 * @param gray исходный кадр @param pw ширина копии @return уменьшенный кадр CV_32F. */
static cv::Mat small_float(const cv::Mat &gray, int pw)
{
    cv::Mat small;
    cv::resize(gray,small,cv::Size(pw,cvRound(gray.rows*(double)pw/gray.cols)),0,0,cv::INTER_AREA);
    small.convertTo(small,CV_32F);
    return small;
}

/** @brief Записать одно измерение в CSV.
 * @param out открытый CSV @param scenario сцена @param map имя снимка @param pw ширина копии
 * @param seed зерно @param frame номер кадра @param method метод @param truth истинный сдвиг @param m измерение. */
static void write_row(FILE *out, const char *scenario, const char *map, int pw, int seed, int frame,
                      const char *method, cv::Point2d truth, const Measurement &m)
{
    cv::Point2d d=m.delta-truth;
    fprintf(out,"%s,%s,%d,%d,%d,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.6f,%.6f,%d,%d,%.6f,%.6f\n",
        scenario,map,pw,seed,frame,method,truth.x,truth.y,m.delta.x,m.delta.y,hypot(d.x,d.y),
        m.response,m.overlap,m.crop,m.psr,m.ms,m.integer_delta.x,m.integer_delta.y,m.roi_w,m.roi_h,
        m.opencv_delta.x,m.opencv_delta.y);
}

/** @brief Задать параметры одного повторяемого сценария.
 * @param name имя сцены @param[out] p параметры генератора; неизвестное имя завершает программу. */
static void scenario_params(const char *name, SynthParams &p)
{
    p.w=960; p.h=540; p.scale=0.35f; p.fov_deg=20.6; p.fps=30;
    p.period=18; p.size=0.65; p.rot_deg=0; p.tilt=0; p.bank=0;
    p.blur=0; p.noise=0; p.shake=0; p.shake_rot=0;
    p.gyro_scale=0; p.gyro_noise=0; p.gyro_bias=0;
    if (!strcmp(name,"stationary")) { p.size=0.001; p.period=18; }
    else if (!strcmp(name,"translation")) {}
    else if (!strcmp(name,"yaw")) { p.size=0.001; p.rot_deg=8; p.period=8; }
    else if (!strcmp(name,"yaw_fast")) { p.size=0.001; p.scale=0.12f; p.rot_deg=170; p.period=1; }
    else if (!strcmp(name,"tilt")) { p.size=0.001; p.tilt=4; p.tilt_hz=0.5; }
    else if (!strcmp(name,"tilt_far")) { p.size=0.001; p.scale=0.12f; p.tilt=25; p.tilt_hz=0.5; }
    else if (!strcmp(name,"combined")) { p.rot_deg=5; p.tilt=3; p.blur=0.25; p.noise=1; }
    else if (!strcmp(name,"noise")) { p.rot_deg=5; p.tilt=3; p.blur=0.5; p.noise=4; }
    else if (!strcmp(name,"gyro")) { p.rot_deg=5; p.tilt=3; p.blur=0.25; p.noise=1; p.gyro_scale=3; p.gyro_noise=0.05; }
    else { fprintf(stderr,"unknown scenario: %s\n",name); exit(2); }
}

/** @brief Прогнать три метода на одинаковых кадрах и сохранить измерения.
 * @param argc число аргументов @param argv снимок, CSV, ширина, кадры, сцена, зерно @return код завершения. */
int main(int argc, char **argv)
{
    if (argc!=7) {
        fprintf(stderr,"usage: phase_synth MAP OUT.csv WIDTH FRAMES SCENARIO SEED\n");
        return 2;
    }
    cv::setNumThreads(1);
    const char *map_path=argv[1], *out_path=argv[2], *scenario=argv[5];
    int pw=atoi(argv[3]), frames=atoi(argv[4]), seed=atoi(argv[6]);
    if (pw<32 || frames<2) return 2;
    SynthParams p;
    scenario_params(scenario,p);
    p.seed=seed;
    if (synth_open(map_path,p)) return 3;
    FILE *out=fopen(out_path,"w");
    if (!out) return 4;
    fprintf(out,"scenario,map,pw,seed,frame,method,true_dx,true_dy,dx,dy,error,response,overlap,crop,psr,ms,integer_dx,integer_dy,roi_w,roi_h,opencv_dx,opencv_dy\n");
    const char *map_name=strrchr(map_path,'/');
    map_name=map_name ? map_name+1 : map_path;
    double f=synth_focal(), height=p.scale*f;
    cv::Point2d center(p.w/2.0,p.h/2.0);
    cv::Matx33d K(f,0,center.x,0,f,center.y,0,0,1), Kinv=K.inv(), I=cv::Matx33d::eye();
    cv::Mat prev_abs_small,prev_abs_mask,prev_small;
    cv::Matx33d prev_r,prev_true_r;
    SynthPose prev_truth{};
    for (int k=0;k<frames;k++) {
        double t=k/p.fps;
        cv::Mat gray;
        synth_render(t,gray);
        SynthPose truth=synth_truth(t);
        SynthImu imu=synth_imu(t);
        cv::Matx33d r=rotation(imu.roll,imu.pitch,imu.yaw), true_r=truth_rotation(truth);
        cv::Mat abs_aligned;
        double begin=cv::getTickCount();
        cv::warpPerspective(gray,abs_aligned,cv::Mat(K*r*Kinv),gray.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
        double abs_prep=(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
        cv::Mat abs_small=small_float(abs_aligned,pw), small=small_float(gray,pw);
        cv::Mat full_mask(gray.size(),CV_8U,cv::Scalar(255)),abs_mask,abs_mask_small;
        cv::warpPerspective(full_mask,abs_mask,cv::Mat(K*r*Kinv),gray.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT);
        cv::resize(abs_mask,abs_mask_small,abs_small.size(),0,0,cv::INTER_NEAREST);
        if (k>0) {
            cv::Vec3d move((truth.x-prev_truth.x)*p.scale,(truth.y-prev_truth.y)*p.scale,0);
            cv::Matx33d translation(0,0,move[0]/height,0,0,move[1]/height,0,0,0);
            cv::Matx33d true_rel=K*prev_true_r.inv()*(true_r-translation)*Kinv;
            cv::Matx33d true_abs=K*(I-translation)*Kinv;
            cv::Point2d expected_abs=expected_delta(I,true_abs,center);
            Measurement a;
            begin=cv::getTickCount();
            correlate(prev_abs_small,abs_small,p.w/(double)pw,a);
            a.ms=abs_prep+(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
            cv::Mat common;
            cv::bitwise_and(prev_abs_mask,abs_mask_small,common);
            a.overlap=cv::countNonZero(common)/(double)common.total();
            a.crop=1;
            write_row(out,scenario,map_name,pw,seed,k,"absolute",expected_abs,a);

            cv::Matx33d rel_warp=K*prev_r.inv()*r*Kinv;
            cv::Point2d expected_rel=expected_delta(rel_warp,true_rel,center);
            begin=cv::getTickCount();
            cv::Mat rel_aligned;
            cv::warpPerspective(gray,rel_aligned,cv::Mat(rel_warp),gray.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
            cv::Mat rel_small=small_float(rel_aligned,pw);
            double rel_prep=(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
            Measurement raw;
            begin=cv::getTickCount();
            correlate(prev_small,rel_small,p.w/(double)pw,raw);
            raw.ms=rel_prep+(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
            raw.crop=1;

            begin=cv::getTickCount();
            cv::Mat mask,mask_small;
            cv::warpPerspective(full_mask,mask,cv::Mat(rel_warp),gray.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT);
            cv::resize(mask,mask_small,rel_small.size(),0,0,cv::INTER_NEAREST);
            cv::erode(mask_small,mask_small,cv::Mat());
            raw.overlap=cv::countNonZero(mask_small)/(double)mask_small.total();
            write_row(out,scenario,map_name,pw,seed,k,"relative",expected_rel,raw);
            Measurement masked;
            masked.overlap=raw.overlap;
            cv::Rect roi=largest_valid_rect(mask_small);
            masked.crop=roi.area()/(double)mask_small.total();
            correlate(prev_small(roi),rel_small(roi),p.w/(double)pw,masked);
            masked.ms=rel_prep+(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
            write_row(out,scenario,map_name,pw,seed,k,"relative_mask",expected_rel,masked);
        }
        prev_abs_small=abs_small; prev_abs_mask=abs_mask_small; prev_small=small;
        prev_r=r; prev_true_r=true_r; prev_truth=truth;
    }
    fclose(out);
    return 0;
}
