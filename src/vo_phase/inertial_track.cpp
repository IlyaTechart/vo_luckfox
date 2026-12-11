/** @file inertial_track.cpp
 * @brief Короткий инерциальный прогноз между привязанными ко времени кадрами.
 */
#include "inertial_track.h"
#include "inertial_core.h"
#include "../flight_controller/fc_client.h"
#include <cmath>

const char *phase_inertial_step(const MetricResult &raw,double focal,MetricResult &out)
{
    static MetricResult prev; ///< Предыдущая экспозиция с окончательным оптическим шагом.
    static bool active=false; ///< Ядро инициализировано на непрерывном участке.
    static float prev_xy[2]; ///< Положение ядра до этого шага.
    static double last_flow; ///< Время последней принятой оптической скорости.
    const double dt=raw.t-prev.t;
    const double dx=raw.x-prev.x, dy=raw.y-prev.y;
    double step_x=dx, step_y=dy, length=raw.dist-prev.dist;
    const auto &p=raw.pose;
    FcImuSample samples[32];
    const bool have_flow=raw.measured && raw.mode==TM_OK && raw.h>0 && dt>0 && dt<=.2;
    const bool aligned=prev.frame>=0 && dt>0 && dt<=.5 && p.ms>prev.pose.ms &&
        p.ms-prev.pose.ms<=500 && prev.pose.valid && p.valid && p.epoch==prev.pose.epoch;
    int count=aligned ? fc_imu_window(p.epoch,prev.pose.ms,p.ms,samples,32) : 0;
    const char *source="optical";
    if (!count || !(raw.h>0) || (!have_flow && raw.t-last_flow>.5)) {
        active=false;
    } else if (!active) {
        if (have_flow) {
            inertial_seed(p.ms,p.angles,dx/dt,dy/dt,raw.h);
            prev_xy[0]=prev_xy[1]=0;
            active=true;
            source="imu_init";
        }
    } else {
        // Между двумя известными измерениями интегрируем трапецию. У правой границы
        // держим последнюю выборку, поскольку следующий отсчёт ещё не относится к этому кадру.
        uint32_t begin=prev.pose.ms;
        for (int i=0;i<count;++i) {
            const uint32_t until=i+1<count ? samples[i+1].ms : p.ms;
            float acc[3],gyro[3];
            const auto &a=samples[i];
            const auto &b=i+1<count ? samples[i+1] : a;
            float mix=b.ms>a.ms ? .5f*(1.f+float(begin-a.ms)/float(b.ms-a.ms)) : 0.f;
            for (int j=0;j<3;++j) {
                acc[j]=a.acc[j]+mix*(b.acc[j]-a.acc[j]);
                gyro[j]=a.gyro[j]+mix*(b.gyro[j]-a.gyro[j]);
            }
            inertial_predict(until,acc,gyro);
            begin=until;
        }
        float xy[2];
        const float *angles=p.att_ms!=prev.pose.att_ms ? p.angles : nullptr;
        active=inertial_correct(angles,raw.h,dx/dt,dy/dt,have_flow ? 3*raw.h/(dt*focal) : 0,xy);
        if (active) {
            step_x=xy[0]-prev_xy[0]; step_y=xy[1]-prev_xy[1];
            length=std::hypot(step_x,step_y);
            prev_xy[0]=xy[0]; prev_xy[1]=xy[1];
            source=have_flow ? "imu_flow" : "imu_predict";
        }
    }
    if (have_flow) last_flow=raw.t;
    const double x=out.x+step_x, y=out.y+step_y, dist=out.dist+length;
    out=raw;
    out.x=x; out.y=y; out.dist=dist;
    if (active && !have_flow) out.mode=TM_PRED;
    prev=raw;
    return source;
}
