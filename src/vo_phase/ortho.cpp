/** @file ortho.cpp @brief Проекция на плоскую землю с общей высотой внутри пары.
 * Ключ -phase-ortho 1 включает режим для бортовой ФК и IMX290. */
#include "ortho.h"
#include <opencv2/imgproc.hpp>
#include <cmath>

KltLens phase_rectify_lens; ///< Профиль обычной ФК, fx=0 отключает коррекцию.
KltLens phase_ortho_lens; ///< Калибровка Full HD, fx=0 отключает режим.

/** @brief Проецирует лучи горизонтальной сетки на искажённое изображение.
 * @param size Размер исходной яркости. @param lens Профиль в пикселях src.
 * @param rot Поворот из горизонтальной системы в камеру.
 * @param origin Луч верхней левой ячейки при единичной высоте.
 * @param spacing Шаг ячейки при единичной высоте.
 * @param[out] map Координаты выборки. @param[in,out] mask Общая маска видимости.
 */
static void project_map(cv::Size size, const KltLens &lens, const cv::Matx33d &rot,
                    cv::Point2d origin, cv::Point2d spacing, cv::Mat &map, cv::Mat &mask)
{
    map.create(mask.size(),CV_32FC2);
    for (int y=0; y<map.rows; ++y) {
        cv::Vec3d ray=rot*cv::Vec3d(origin.x,origin.y+y*spacing.y,1);
        const cv::Vec3d step=rot*cv::Vec3d(spacing.x,0,0);
        for (int x=0; x<map.cols; ++x,ray+=step) {
            cv::Point2f uv(-1,-1);
            if (ray[2]>1e-5)
                uv=klt_lens_pixel(lens,{ray[0]/ray[2],ray[1]/ray[2]});
            if (!(uv.x>=0 && uv.y>=0 && uv.x<size.width-1 && uv.y<size.height-1)) {
                mask.at<uchar>(y,x)=0;
                uv={-1,-1};
            }
            map.at<cv::Vec2f>(y,x)={uv.x,uv.y};
        }
    }
}

void phase_rectify_map(cv::Size size, cv::Point2d spacing, cv::Mat &map, cv::Mat &mask)
{
    mask = cv::Mat(size,CV_8U,cv::Scalar(255));
    // Выходная камера имеет тот же центральный луч и фокус, что и матрица K для IMU.
    const cv::Point2d origin(-size.width*.5*spacing.x,-size.height*.5*spacing.y);
    project_map(size,klt_lens_resize(phase_rectify_lens,size),cv::Matx33d::eye(),
                origin,spacing,map,mask);
}

void phase_ortho_pair(const cv::Mat &a, const cv::Mat &b, cv::Matx33d ra, cv::Matx33d rb,
                      double yaw, cv::Size full, cv::Size size, double focal, cv::Point2d hint,
                      cv::Mat &left, cv::Mat &right, cv::Mat &mask)
{
    const double c=cos(yaw),s=sin(yaw);
    const cv::Matx33d level(c,s,0,-s,c,0,0,0,1);
    ra=level*ra;
    rb=level*rb;
    mask=cv::Mat(size,CV_8U,cv::Scalar(255));
    if (ra(2,2)<=1e-5 || rb(2,2)<=1e-5) {
        mask.setTo(0);
        left=cv::Mat::zeros(size,CV_8U);
        right=cv::Mat::zeros(size,CV_8U);
        return;
    }
    // Общий центр выбирается по оптической оси опоры; обе сетки смотрят на тот же участок.
    const cv::Point2d spacing(full.width/(focal*size.width),full.height/(focal*size.height));
    const cv::Point2d origin(ra(0,2)/ra(2,2)-.5*(size.width-1)*spacing.x,
                             ra(1,2)/ra(2,2)-.5*(size.height-1)*spacing.y);
    const KltLens lens=klt_lens_resize(phase_ortho_lens,a.size());
    cv::Mat map;
    project_map(a.size(),lens,ra.t(),origin,spacing,map,mask);
    cv::remap(a,left,map,cv::Mat(),cv::INTER_LINEAR);
    project_map(b.size(),lens,rb.t(),origin+hint/focal,spacing,map,mask);
    cv::remap(b,right,map,cv::Mat(),cv::INTER_LINEAR);
}
