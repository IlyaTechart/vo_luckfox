/** @file odometry.cpp
 * @brief Преобразование осей и оценка скорости для выхода орто-ФК на Zero. */
#include "odometry.h"
#include <cstring>
#include "../flight_controller/fc_client.h"

MetricPose odometry_pose(OdometryHeading &heading,const MavState &mav,double t,double psi,double rotation)
{
    constexpr unsigned attitude=1, uninitialized=1024;
    constexpr double turn=2*M_PI, tolerance=3*M_PI/180.;
    const double boot=t+mav.sync_offset;
    // Смена GPS/VO не сбрасывает привязку. После перезапуска ФК старый север ненадёжен.
    if (mav.sync_valid && heading.epoch!=mav.sync_epoch) {
        heading=OdometryHeading{};
        heading.epoch=mav.sync_epoch;
    }
    if (!mav.sync_valid || (mav.att_alignment!=1 && mav.att_alignment!=2) ||
        !(boot>0 && boot<4294967.) || !(std::abs(boot-mav.att_used_boot_s)<=.08) ||
        !(mav.t_ekf>0 && t-mav.t_ekf>=-.2 && t-mav.t_ekf<=1.5) ||
        (mav.ekf_flags & (attitude|uninitialized))!=attitude ||
        !std::isfinite(psi+rotation+mav.roll+mav.pitch+mav.yaw)) {
        heading.start=0;
        return {};
    }
    const double local_yaw=psi-rotation;
    if (!std::isfinite(heading.offset)) {
        // При запуске EKF курс может временно стать нулём до привязки по компасу.
        // Сравниваем по кратчайшей дуге, чтобы переход +179° → −179° не рвал окно.
        const double delta=std::remainder(mav.yaw-local_yaw,turn);
        if (!heading.start || t<=heading.last || t-heading.last>.12 ||
            std::abs(std::remainder(mav.yaw-heading.first_yaw,turn))>tolerance ||
            std::abs(std::remainder(delta-heading.first_delta,turn))>tolerance) {
            heading.start=t;
            heading.first_yaw=mav.yaw;
            heading.first_delta=delta;
        }
        heading.last=t;
        if (t-heading.start<2.) return {};
        // В момент привязки итоговый угол точно совпадает с ATTITUDE этого кадра.
        heading.offset=delta;
    }
    // Положительная поправка шага в плоскости вправо/вперёд уменьшает курс FRD.
    // MetricPose хранит FLU, поэтому меняются знаки тангажа и курса.
    MetricPose pose{(uint32_t)(boot*1000),mav.att_boot_ms,mav.sync_epoch,
                    {mav.roll,-mav.pitch,(float)std::remainder(-local_yaw-heading.offset,turn)},true};
    pose.heading_offset=heading.offset;
    // Высота ФК имеет свой знак и начало отсчёта. Не добавляем высоту установки камеры.
    const double age=boot-mav.pos_used_boot_s;
    if (mav.t_pos>0 && (mav.pos_alignment==1 || mav.pos_alignment==2) &&
        age>=0 && age<=.2 && std::isfinite(mav.alt_rel)) pose.fc_down_m=-mav.alt_rel;
    return pose;
}

bool odometry_step(OdometryState &s,const MetricResult &r,OdometryPacket &out)
{
    const auto &p=r.pose;
    // Для GRF рельеф влияет на масштаб XY. Вертикаль ФК нельзя считать независимой оценкой VO.
    const double down_m = r.grf_confirmed ? p.fc_down_m : r.laser_zero_m-r.laser_vertical_m;
    const bool vertical_ok = r.grf_confirmed ? r.laser_session!=0 :
        r.laser_zero_valid && r.laser_zero_m >= MetricTrack::zero_min_mm*.001 &&
        r.laser_zero_m <= MetricTrack::zero_max_mm*.001 && down_m<=-.2;
    // После переноса опоры, прогноза или отказа лазера разность координат не даёт скорость.
    if (!vertical_ok || !std::isfinite(down_m) ||
        !r.measured || r.mode!=TM_OK || !p.valid || !(r.h>=.2) ||
        !std::isfinite(r.h+r.current_x+r.current_y+r.t+r.laser_vertical_m) ||
        !(r.t>0 && r.t<1e12) || !(r.laser_vertical_m>=.2) ||
        !r.reason || std::strcmp(r.reason,"laser_confirmed") ||
        !std::isfinite(p.angles[0]+p.angles[1]+p.angles[2]+p.heading_offset)) {
        s.count=0;
        return false;
    }
    // В MetricPose оси FLU. В MAVLink корпус и локальная система имеют оси FRD.
    const double roll=p.angles[0], pitch=-p.angles[1], yaw=-p.angles[2];
    if (std::cos(roll)*std::cos(pitch)<=.2) {
        s.count=0;
        return false;
    }
    if (!s.initialized || s.epoch!=p.epoch || s.session!=r.laser_session) {
        if (s.initialized) ++s.reset;
        s.initialized=true;
        s.epoch=p.epoch;
        s.session=r.laser_session;
        s.count=0;
    }
    // current_* уже учитывает стабилизацию прямых. У среднего для графика переменное запаздывание.
    // В треке X направлен вправо, Y вперёд. Поворачиваем до вычисления скорости,
    // чтобы и координаты, и производная имели одни оси север/восток.
    const double c=std::cos(p.heading_offset), sn=std::sin(p.heading_offset);
    const OdometryState::Fix point{r.t,c*r.current_y-sn*r.current_x,
                                  sn*r.current_y+c*r.current_x,down_m};
    if (s.count) {
        const double gap=r.t-s.fixes[s.count-1].t;
        if (gap<=0 || gap>.12) s.count=0;
    }
    // База до 160 мс уменьшает шум производной. Используем время кадров, а не время выдачи.
    unsigned drop=0;
    while (drop<s.count && (r.t-s.fixes[drop].t>.161 || s.count-drop>=8)) ++drop;
    if (drop) {
        s.count-=drop;
        std::memmove(s.fixes,s.fixes+drop,s.count*sizeof(point));
    }
    s.fixes[s.count++]=point;
    const auto &start=s.fixes[0];
    const double dt=r.t-start.t;
    if (dt<.075) return false;
    const double vx=(point.x-start.x)/dt, vy=(point.y-start.y)/dt, vz=(point.z-start.z)/dt;
    const double cr=std::cos(roll/2), sr=std::sin(roll/2);
    const double cp=std::cos(pitch/2), sp=std::sin(pitch/2);
    const double cy=std::cos(yaw/2), sy=std::sin(yaw/2);
    const double w=cr*cp*cy+sr*sp*sy, x=sr*cp*cy-cr*sp*sy;
    const double y=cr*sp*cy+sr*cp*sy, z=cr*cp*sy-sr*sp*cy;
    out={};
    out.version=ODOM_VERSION;
    out.us=(uint64_t)std::llround(r.t*1e6);
    out.epoch=p.epoch;
    out.reset=s.reset;
    out.xyz[0]=point.x; out.xyz[1]=point.y; out.xyz[2]=point.z;
    out.q[0]=w; out.q[1]=x; out.q[2]=y; out.q[3]=z;
    // ArduCopter сам повернёт скорость кватернионом q. Передаём R(q)^T * v.
    out.velocity[0]=(1-2*(y*y+z*z))*vx+2*(x*y+w*z)*vy+2*(x*z-w*y)*vz;
    out.velocity[1]=2*(x*y-w*z)*vx+(1-2*(x*x+z*z))*vy+2*(y*z+w*x)*vz;
    out.velocity[2]=2*(x*z+w*y)*vx+2*(y*z-w*x)*vy+(1-2*(x*x+y*y))*vz;
    for (int i=0;i<3;++i)
        if (!std::isfinite(out.xyz[i]) || !std::isfinite(out.velocity[i])) return false;
    return true;
}
