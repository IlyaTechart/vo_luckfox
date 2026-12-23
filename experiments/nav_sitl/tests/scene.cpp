/** @file scene.cpp
 * @brief Известное движение над плоскостью с текстурой. Запускается из test_scene.py.
 * На stdout идут кадры Full HD, рядом с ними создаются таблицы датчиков для vo_pc.
 */
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <cmath>

/** @brief Нарисовать кадры камеры над неподвижной поверхностью без алгоритмов трекера.
 * @return Ноль, если сцена и таблицы сформированы.
 */
int main()
{
    cv::setNumThreads(1);
    cv::RNG rng(42);
    cv::Mat coarse(256,256,CV_8U), detail(4096,4096,CV_8U), texture;
    rng.fill(coarse,cv::RNG::UNIFORM,0,255);
    rng.fill(detail,cv::RNG::UNIFORM,0,255);
    cv::resize(coarse,texture,detail.size(),0,0,cv::INTER_LINEAR);
    cv::addWeighted(texture,.75,detail,.25,0,texture);
    // Используем независимую обратную проекцию из calib3d с калибровкой IMX290.
    cv::Matx33d K(1447.5484061,0,930.874668624,0,1444.43612833,609.804347338,0,0,1);
    cv::Vec<double,5> dist(-.386990855036,.119741396653,-.001886741835,-.001706236165,0);
    cv::Mat rays(1080,1920,CV_32FC2), map, y;
    for (int row=0;row<rays.rows;++row)
        for (int col=0;col<rays.cols;++col) rays.at<cv::Vec2f>(row,col)={float(col),float(row)};
    cv::Mat flat=rays.reshape(2,1);
    cv::undistortPoints(flat,flat,K,dist);
    FILE *camera=fopen("camera.csv","w"), *laser=fopen("laser.csv","w"), *gyro=fopen("gyro.csv","w");
    if (!camera || !laser || !gyro) return 1;
    fprintf(camera,"frame,t,roll,pitch,yaw,fc_m,epoch\n");
    fprintf(laser,"t,mm,session,seq\n");
    fprintf(gyro,"t,y,z\n");
    double north=0,east=0,angle=0;
    for (int i=0;i<260;++i) {
        const double t=i*.04;
        const double rate=(i>=150 && i<200) ? .2 : 0.;
        if (i>=30 && i<90) north+=.12;
        if (i>=90 && i<150) east+=.12;
        angle+=rate*.04;
        fprintf(camera,"%d,%.2f,0,0,%.8f,24,1\n",i,t,angle);
        fprintf(gyro,"%.2f,0,%.3f\n",t,rate);
        if (i<210 && i%3==0) fprintf(laser,"%.2f,24000,1,%d\n",t,1+i/3);
        // 60 пикселей текстуры на метр. Ось Y текстуры смотрит на юг.
        const double c=1440*cos(angle),s=1440*sin(angle);
        cv::transform(rays,map,cv::Matx23d(c,-s,2048+60*east,s,c,2048-60*north));
        cv::remap(texture,y,map,cv::Mat(),cv::INTER_LINEAR,cv::BORDER_WRAP);
        if (fwrite(y.data,1,y.total(),stdout)!=y.total()) return 2;
    }
    return fclose(camera) || fclose(laser) || fclose(gyro) || fflush(stdout);
}
