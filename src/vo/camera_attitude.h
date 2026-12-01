/** @file camera_attitude.h
 * @brief Ориентация камеры, направленной вниз; нос соответствует верху кадра.
 */
#pragma once
#include <cmath>
#include <opencv2/core.hpp>

/** @brief Система осей входных углов. Синтетика задаёт углы непосредственно в осях камеры. */
enum class ImuAxes { Camera, BodyFRD };

/** @brief Матрица наклона в осях изображения: x вправо, y вниз, z вдоль луча.
 * @param[in] roll Крен в исходной системе, рад.
 * @param[in] pitch Тангаж в исходной системе, рад.
 * @param[in] axes Система исходных углов.
 * @return Поворот луча наклонённой камеры в систему горизонтальной камеры при том же курсе.
 */
inline cv::Matx33d camera_tilt(double roll, double pitch, ImuAxes axes)
{
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const cv::Matx33d rx(1,0,0, 0,cr,-sr, 0,sr,cr);
    const cv::Matx33d ry(cp,0,sp, 0,1,0, -sp,0,cp);
    const cv::Matx33d tilt = ry * rx;
    if (axes == ImuAxes::Camera) return tilt;
    // Вперёд → −y, вправо → +x, вниз → +z. Курс вокруг общей оси z.
    const cv::Matx33d body_to_camera(0,1,0, -1,0,0, 0,0,1);
    return body_to_camera * tilt * body_to_camera.t();
}
