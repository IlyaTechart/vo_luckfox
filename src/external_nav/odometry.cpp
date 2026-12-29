/** @file odometry.cpp
 * @brief Поза со скоростью или приращения в корпусе для орто-ФК. Проверка через ctest -R mav_sync. */
#include "odometry.h"
#include <cstring>
#include "../flight_controller/fc_client.h"

/** @brief Проверить ориентацию и часы независимо от способа выдачи.
 * @param mav Снимок с UART. @param t Экспозиция, с. @return Пригодность углов. */
static bool attitude_ready(const MavState &mav,double t)
{
    constexpr unsigned attitude=1, uninitialized=1024;
    const double boot=t+mav.sync_offset;
    return mav.sync_valid && (mav.att_alignment==1 || mav.att_alignment==2) &&
        boot>0 && boot<4294967. && std::abs(boot-mav.att_used_boot_s)<=.08 &&
        mav.t_ekf>0 && t-mav.t_ekf>=-.2 && t-mav.t_ekf<=1.5 &&
        (mav.ekf_flags & (attitude|uninitialized))==attitude &&
        std::isfinite(mav.roll+mav.pitch);
}

MetricPose odometry_pose(OdometryHeading &heading,const MavState &mav,double t,double psi,double rotation)
{
    constexpr double turn=2*M_PI, tolerance=3*M_PI/180.;
    const double boot=t+mav.sync_offset;
    // Смена GPS/VO не сбрасывает привязку. После перезапуска ФК старый север ненадёжен.
    if (mav.sync_valid && heading.epoch!=mav.sync_epoch) {
        heading=OdometryHeading{};
        heading.epoch=mav.sync_epoch;
    }
    if (!attitude_ready(mav,t) || !std::isfinite(psi+rotation+mav.yaw)) {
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

MetricPose body_pose(const MavState &mav,double t,double yaw,float response)
{
    if (!attitude_ready(mav,t) || !std::isfinite(yaw) || !std::isfinite(response) ||
        !(response>0) || std::cos(mav.roll)*std::cos(mav.pitch)<=.2) return {};
    MetricPose p{(uint32_t)((t+mav.sync_offset)*1000),mav.att_boot_ms,mav.sync_epoch,
                 {mav.roll,-mav.pitch,(float)std::remainder(-yaw,2*M_PI)},true};
    p.response=response;
    if (mav.baro_series && std::isfinite(mav.baro_height_m) && std::isfinite(mav.baro_used_boot_s)) {
        p.baro_height_m=mav.baro_height_m;
        p.baro_used_boot_s=mav.baro_used_boot_s;
        p.baro_series=mav.baro_series;
    }
    return p;
}

void body_delta_add(BodyDelta &s,const MetricResult &r)
{
    const auto &p=r.pose;
    const bool scale=r.grf_confirmed || (r.laser_zero_valid &&
        r.laser_zero_m>=MetricTrack::zero_min_mm*.001 && r.laser_zero_m<=MetricTrack::zero_max_mm*.001 &&
        r.laser_vertical_m-r.laser_zero_m>=.2);
    if (!scale || !r.laser_session || !p.valid || !r.measured || r.mode!=TM_OK ||
        !r.reason || std::strcmp(r.reason,"laser_confirmed") || !(r.t>0 && r.t<1e12) ||
        !std::isfinite(r.step_x+r.step_y+r.end_height+r.h+r.laser_vertical_m) ||
        r.end_height<.2 || r.h<.2 || r.laser_vertical_m<.2 || !(p.response>0) ||
        !std::isfinite(p.angles[0]+p.angles[1]+p.angles[2]+p.response)) {
        s={};
        return;
    }
    const uint64_t us=(uint64_t)std::llround(r.t*1e6);
    const double yaw=-p.angles[2];
    const double turn=std::remainder(yaw+s.last.angles[2],2*M_PI);
    // Скачок ориентации после переинициализации EKF не является физическим поворотом.
    const double dr=std::remainder(p.angles[0]-s.last.angles[0],2*M_PI);
    const double dp=p.angles[1]-s.last.angles[1];
    if (!s.end || s.session!=r.laser_session || p.epoch!=s.last.epoch ||
        !p.baro_series || p.baro_series!=s.last.baro_series ||
        us<=s.end || us-s.end>120000 || us-s.begin>DELTA_MAX_US ||
        std::sqrt(dr*dr+dp*dp+turn*turn)>6.e-6*(us-s.end)) {
        s={};
        s.first=p;
        s.begin=us;
        s.session=r.laser_session;
    } else {
        // Все шаги одного сообщения нужны в осях ПОСЛЕДНЕГО кадра. Сначала переносим
        // уже собранную часть, затем снимаем поворот локального трека с нового шага.
        const double c=std::cos(turn), sn=std::sin(turn), f=s.forward, right=s.right;
        const double cy=std::cos(yaw), sy=std::sin(yaw);
        s.forward=c*f+sn*right + cy*r.step_y+sy*r.step_x;
        s.right=-sn*f+c*right - sy*r.step_y+cy*r.step_x;
        s.confidence=std::fmin(s.confidence,100.f*p.response);
    }
    s.end=us;
    s.last=p;
}

/** @brief Получить кватернион поворота из FRD в локальные оси только для разности ориентаций.
 * @param p Поза FLU. @param[out] q Единичный кватернион w,x,y,z. */
static void body_quaternion(const MetricPose &p,double q[4])
{
    const double cr=std::cos(.5*p.angles[0]), sr=std::sin(.5*p.angles[0]);
    const double cp=std::cos(-.5*p.angles[1]), sp=std::sin(-.5*p.angles[1]);
    const double cy=std::cos(-.5*p.angles[2]), sy=std::sin(-.5*p.angles[2]);
    q[0]=cr*cp*cy+sr*sp*sy;
    q[1]=sr*cp*cy-cr*sp*sy;
    q[2]=cr*sp*cy+sr*cp*sy;
    q[3]=cr*cp*sy-sr*sp*cy;
}

bool body_delta_take(BodyDelta &s,VisionDeltaPacket &out)
{
    // При удержании одного и того же отсчёта ждём следующего, сохраняя сумму шагов.
    if (!s.begin || s.end<=s.begin || !s.first.baro_series ||
        s.first.baro_series!=s.last.baro_series ||
        !(s.last.baro_used_boot_s>s.first.baro_used_boot_s)) return false;
    // Сначала вертикаль в местной системе (вниз положительно), затем поворот всего вектора в FRD.
    const double down=s.first.baro_height_m-s.last.baro_height_m;
    if (!std::isfinite(down)) return false;
    out={};
    out.version=DELTA_VERSION;
    out.us=s.end;
    out.dt_us=s.end-s.begin;
    out.epoch=s.last.epoch;
    out.confidence=s.confidence;
    const double roll=s.last.angles[0], pitch=-s.last.angles[1];
    const double cr=std::cos(roll), sr=std::sin(roll), cp=std::cos(pitch), sp=std::sin(pitch);
    const double z=sp*s.forward+cp*down;
    out.position[0]=cp*s.forward-sp*down;
    out.position[1]=cr*s.right+sr*z;
    out.position[2]=-sr*s.right+cr*z;
    // Вектор короткого поворота из conj(q0)*q1 сохраняет знак при переходе через ±180°.
    double a[4],b[4];
    body_quaternion(s.first,a);
    body_quaternion(s.last,b);
    const double w=a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3];
    const double x=a[0]*b[1]-a[1]*b[0]-a[2]*b[3]+a[3]*b[2];
    const double y=a[0]*b[2]+a[1]*b[3]-a[2]*b[0]-a[3]*b[1];
    const double v=a[0]*b[3]-a[1]*b[2]+a[2]*b[1]-a[3]*b[0];
    const double n=std::sqrt(x*x+y*y+v*v);
    const double k=std::copysign(n>1e-10 ? 2*std::atan2(n,std::abs(w))/n : 2.,w);
    out.angle[0]=k*x;
    out.angle[1]=k*y;
    out.angle[2]=k*v;
    s.first=s.last;
    s.begin=s.end;
    s.forward=s.right=0;
    s.confidence=100;
    return true;
}

bool body_delta_frame(BodyDelta &body,GroundDelta &g,const MetricFrame &f,
                      const MavState &m,VisionDeltaPacket &out)
{
    if (!f.pose.valid || !f.tracked || f.mode!=TM_OK || f.initialized) {
        body={};
        g={};
        return false;
    }
    // Лазер может подтвердить сразу несколько кадров. Не заполняем паузы между его ответами.
    if (body.end) {
        g={};
        return body_delta_take(body,out);
    }
    const auto norm=[](const float v[3]) { return std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); };
    // Одной пропажи дальности недостаточно. Проверяем момент измерения IMU по часам полётника.
    const double spin=norm(m.gyro),acc_error=std::abs(norm(m.acc)-9.80665);
    if (!(f.t>0 && f.t<1e12 && std::isfinite(f.px+f.py) && f.pose.response>=.5f &&
          m.t_imu>0 && std::abs(m.imu_ms*.001-(f.t+m.sync_offset))<=.1 &&
          spin<.08 && acc_error<.8)) {
        g={};
        return false;
    }
    const uint64_t us=std::llround(f.t*1e6);
    bool restart=!g.last || g.epoch!=f.pose.epoch || us<=g.last || us-g.last>120000;
    const bool quiet=spin<.02 && acc_error<.4;
    if (!restart) {
        // При дрожании разнонаправленные шаги компенсируются, при переносе — складываются.
        const double dx=f.px-g.x,dy=f.py-g.y,step=std::hypot(dx,dy);
        g.dx+=.1*(dx-g.dx);
        g.dy+=.1*(dy-g.dy);
        g.step+=.1*(step-g.step);
        if (step>3 || std::hypot(f.px-g.x0,f.py-g.y0)>6) g.jitter=us;
        if (g.jitter && us-g.jitter<400000) {
            const bool directed=std::hypot(g.dx,g.dy)>.8*g.step;
            restart=!quiet || !g.quiet_since || step>8 || directed;
        }
    }
    if (restart) {
        g={};
        g.since=us;
        g.epoch=f.pose.epoch;
        g.x0=f.px;
        g.y0=f.py;
    }
    if (!quiet) g.quiet_since=0;
    else if (!g.quiet_since) g.quiet_since=us;
    g.last=us;
    g.x=f.px;
    g.y=f.py;
    g.confidence=std::fmin(g.confidence,100.f*f.pose.response);
    // Первые 200 мс только наблюдаем. Следующие интервалы отправляем примерно по 5 Гц.
    if (us-(g.begin ? g.begin : g.since)<190000) return false;
    const uint64_t begin=g.begin;
    g.begin=us;
    g.x0=f.px;
    g.y0=f.py;
    const float confidence=g.confidence;
    g.confidence=100;
    if (!begin || us-begin>DELTA_MAX_US) return false;
    out={};
    // До двух чистых окон владелец UART дополнительно требует разоружённый борт.
    const bool jitter=g.jitter && us-g.jitter<400000;
    if (jitter && (!g.quiet_since || us-g.quiet_since<380000)) return false;
    out.version=jitter ? DISARMED_GROUND_VERSION : GROUND_VERSION;
    out.us=us;
    out.dt_us=us-begin;
    out.epoch=g.epoch;
    out.confidence=confidence;
    return true;
}
