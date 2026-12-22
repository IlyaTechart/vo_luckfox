/** @file odometry.cpp
 * @brief Преобразование осей и оценка скорости для выхода орто-ФК на Zero. */
#include "odometry.h"
#include <cstring>
#include "../flight_controller/fc_client.h"

MetricPose odometry_pose(const MavState &mav,double t,double psi,double rotation)
{
    const double boot=t+mav.sync_offset;
    if (!mav.sync_valid || (mav.att_alignment!=1 && mav.att_alignment!=2) ||
        !(boot>0 && boot<4294967.) || !(std::abs(boot-mav.att_used_boot_s)<=.08) ||
        !std::isfinite(psi+rotation+mav.roll+mav.pitch)) return {};
    // Положительная поправка шага в плоскости вправо/вперёд уменьшает курс FRD.
    // MetricPose хранит FLU, поэтому меняются знаки тангажа и курса.
    return {(uint32_t)(boot*1000),mav.att_boot_ms,mav.sync_epoch,
            {mav.roll,-mav.pitch,(float)(rotation-psi)},true};
}

bool odometry_step(OdometryState &s,const MetricResult &r,OdometryPacket &out)
{
    const auto &p=r.pose;
    // Для Z нужен подъём над площадкой, для масштаба XY использована полная высота.
    const double rise = r.laser_vertical_m-r.laser_zero_m;
    // После переноса опоры, прогноза или отказа лазера разность координат не даёт скорость.
    if (!r.laser_zero_valid || !(r.laser_zero_m >= MetricTrack::zero_min_mm*.001 &&
        r.laser_zero_m <= MetricTrack::zero_max_mm*.001) || !(rise>=.2) ||
        !r.measured || r.mode!=TM_OK || !p.valid || !(r.h>=.2) ||
        !std::isfinite(r.h+r.current_x+r.current_y+r.t+r.laser_vertical_m) ||
        !(r.t>0 && r.t<1e12) || !(r.laser_vertical_m>=.2) ||
        !r.reason || std::strcmp(r.reason,"laser_confirmed") ||
        !std::isfinite(p.angles[0]+p.angles[1]+p.angles[2])) {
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
    const OdometryState::Fix point{r.t,r.current_y,r.current_x,-rise};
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
