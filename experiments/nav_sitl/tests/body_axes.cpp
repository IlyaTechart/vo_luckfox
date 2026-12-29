/** @file body_axes.cpp
 * @brief Проверка поворотов VO в FRD по независимым матрицам OpenCV.
 * Сборка и запуск описаны в docs/research/vo_axes_1229.md.
 */
#include "external_nav/odometry.h"
#include "flight_controller/fc_client.h"
#include <opencv2/calib3d.hpp>
#include <cstdio>

/** @brief Получить оси корпуса в NED композицией трёх элементарных вращений.
 * @param rpy Крен, тангаж, курс в радианах. @return Матрица из FRD в NED.
 */
static cv::Matx33d orientation(cv::Vec3d rpy)
{
    cv::Matx33d result=cv::Matx33d::eye();
    for (int i=2;i>=0;--i) {
        cv::Vec3d axis{};
        axis[i]=rpy[i];
        cv::Matx33d part;
        cv::Rodrigues(axis,part);
        result=result*part;
    }
    return result;
}

/** @brief Сравнить пакет с заданным движением в осях последнего кадра.
 * @param rpy Начальная ориентация. @param turn Изменения углов Эйлера.
 * @param step Перемещение в осях NED, м. @param[out] max_p Максимальная ошибка положения.
 * @param[out] max_a Максимальная ошибка поворота. @return Успешна ли выдача и сверка.
 */
static bool test(cv::Vec3d rpy,cv::Vec3d turn,cv::Vec3d step,double &max_p,double &max_a)
{
    BodyDelta batch{};
    for (int i=0;i<=3;++i) {
        MavState m{};
        const auto a=rpy+turn*(i/3.);
        const double t=10+i*.04;
        m.sync_valid=m.att_alignment=m.ekf_flags=m.baro_series=1;
        m.t_ekf=m.att_used_boot_s=m.baro_used_boot_s=t;
        m.roll=a[0];
        m.pitch=a[1];
        m.yaw=std::remainder(a[2],2*CV_PI);
        m.baro_height_m=100.-step[2]*i/3.;
        MetricResult r{};
        r.pose=body_pose(m,t,m.yaw,1);
        r.mode=TM_OK;
        r.measured=r.grf_confirmed=true;
        r.reason="laser_confirmed";
        r.laser_session=1;
        r.h=r.end_height=r.laser_vertical_m=18.;
        r.t=t;
        // В треке VO горизонтальные координаты идут в порядке восток, север.
        r.step_x=i ? step[1]/3. : 0.;
        r.step_y=i ? step[0]/3. : 0.;
        body_delta_add(batch,r);
    }
    VisionDeltaPacket p{};
    if (!body_delta_take(batch,p) || p.dt_us!=120000) return false;
    const auto end=orientation(rpy+turn);
    cv::Vec3d expected_angle;
    cv::Rodrigues(orientation(rpy).t()*end,expected_angle);
    cv::Vec3d expected_position=end.t()*step;
    for (int i=0;i<3;++i) {
        const double ep=std::abs(expected_position[i]-p.position[i]);
        const double ea=std::abs(expected_angle[i]-p.angle[i]);
        if (!(ep<1e-6 && ea<1e-6)) return false;
        max_p=std::max(max_p,ep);
        max_a=std::max(max_a,ea);
    }
    return true;
}

/** @brief Проверить направления и повороты, включая пересечение 180 градусов.
 * @return Ноль при прохождении всех проверок.
 */
int main()
{
    int count=0;
    double max_p=0,max_a=0;
    for (double r : {-20.,0.,10.})
    for (double p : {-15.,0.,10.})
    for (double y : {-179.,-90.,0.,90.,179.})
    for (double dy : {-3.,0.,3.})
    for (int i=0;i<3;++i)
    for (double sign : {-1.,1.}) {
        const cv::Vec3d start=cv::Vec3d(r,p,y)*(CV_PI/180.);
        cv::Vec3d step{},turn{};
        step[i]=sign*.24;
        if (dy) turn=cv::Vec3d(1.,-1.,dy)*(CV_PI/180.);
        if (!test(start,turn,step,max_p,max_a)) {
            printf("FAIL roll=%g pitch=%g yaw=%g dy=%g axis=%d sign=%g\n",r,p,y,dy,i,sign);
            return 1;
        }
        ++count;
    }
    printf("PASS %d max_position_m=%.9g max_angle_rad=%.9g\n",count,max_p,max_a);
    return 0;
}
