/** @file fc_history.cpp
 * @brief История углов и позиции ФК. Вход из потока IPC, чтение из потока камеры.
 */
#include "fc_history.h"
#include <math.h>
#include <pthread.h>
#include <time.h>

static MavState ms{}; ///< Последний снимок и история защищены ms_mtx.
static pthread_mutex_t ms_mtx = PTHREAD_MUTEX_INITIALIZER;
static double last_publish;
/** @brief Время публикации и захвата в общей шкале платы. @return Секунды CLOCK_MONOTONIC. */
static double mono()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return t.tv_sec+t.tv_nsec*1e-9;
}
/** @brief Исходное измерение для совмещения с задержанным кадром камеры. */
struct Measurement {
    double boot, receive; ///< время измерения контроллера и получения на плате
    double values[8]; ///< углы или координаты/высоты/скорости
};
static Measurement attitudes[256], positions[128]; ///< Кольца измерений под mutex клиента.
static FcImuSample inertial[256]; ///< Кольцо по исходным меткам ФК.
static unsigned imu_count; ///< Номер следующего слота.
static unsigned att_count=0, pos_count=0; ///< число измерений текущей эпохи

/** @brief Найти значения для кадра без ожидания будущих пакетов.
 * @param data кольцо @param size ёмкость @param count счётчик @param target boot-время кадра
 * @param max_age максимум удержания @param angular углы в радианах @param result оценка
 * @param original исходная метка нижней опоры @return 1 удержание, 2 интерполяция, 3 нет данных.
 */
static int sample_at(const Measurement *data,unsigned size,unsigned count,double target,
                     double max_age,bool angular,Measurement &result,uint32_t &original)
{
    const Measurement *a=NULL,*b=NULL;
    for (unsigned i=0;i<count && i<size;++i) {
        const Measurement *m=&data[i];
        if (m->boot<=target && (!a || m->boot>a->boot)) a=m;
        if (m->boot>target && (!b || m->boot<b->boot)) b=m;
    }
    if (!a || target-a->boot>max_age) return 3;
    result=*a; original=(uint32_t)llround(a->boot*1000);
    if (!b || b->boot-a->boot>max_age) return 1;
    double k=(target-a->boot)/(b->boot-a->boot);
    for (int i=0;i<8;++i) {
        double delta=b->values[i]-a->values[i];
        if (angular) delta=atan2(sin(delta),cos(delta));
        result.values[i]+=k*delta;
    }
    result.boot=target;
    return 2;
}


void fc_frame(MavState *out,double capture_t)
{
    pthread_mutex_lock(&ms_mtx);
    *out=ms;
    if (mono()-last_publish > .5) { *out=MavState{}; }
    out->att_used_boot_s=out->att_boot_ms*.001;
    out->pos_used_boot_s=out->pos_boot_ms*.001;
    if (out->sync_valid) {
        double target=capture_t+ms.sync_offset;
        Measurement a={},p={};
        out->att_alignment=sample_at(attitudes,256,att_count,target,.2,true,a,out->att_boot_ms);
        out->pos_alignment=sample_at(positions,128,pos_count,target,.5,false,p,out->pos_boot_ms);
        out->t_att=out->att_alignment==3?0:a.receive;
        out->t_pos=out->pos_alignment==3?0:p.receive;
        out->att_used_boot_s=out->att_alignment==3?NAN:a.boot;
        out->pos_used_boot_s=out->pos_alignment==3?NAN:p.boot;
        if (out->t_att) { out->roll=a.values[0]; out->pitch=a.values[1]; out->yaw=a.values[2]; }
        if (out->t_pos) {
            out->alt_rel=p.values[0]; out->alt_msl=p.values[1]; out->lat=p.values[2]; out->lon=p.values[3];
            out->vn=p.values[4]; out->ve=p.values[5]; out->vd=p.values[6];
        }
    }
    pthread_mutex_unlock(&ms_mtx);
}


void fc_latest(MavState *out)
{
    pthread_mutex_lock(&ms_mtx);
    *out = mono()-last_publish <= .5 ? ms : MavState{};
    pthread_mutex_unlock(&ms_mtx);
}

void fc_history_accept(const FcPacket &packet,bool gap)
{
    const FcTelemetry &s=packet.data;
    pthread_mutex_lock(&ms_mtx);
    if (gap || s.sync_epoch!=ms.sync_epoch) {
        imu_count=att_count=pos_count=0;
    }
    if (s.t_imu && s.t_imu!=ms.t_imu && (!imu_count || s.imu_ms>inertial[(imu_count-1)%256].ms)) {
        FcImuSample &sample=inertial[imu_count++ % 256];
        sample.ms=s.imu_ms;
        for (int i=0;i<3;++i) { sample.acc[i]=s.acc[i]; sample.gyro[i]=s.gyro[i]; }
    }
    if (s.t_att && s.t_att!=ms.t_att)
        attitudes[att_count++ % 256]={s.att_boot_ms*.001,s.t_att,{s.roll,s.pitch,s.yaw}};
    if (s.t_pos && s.t_pos!=ms.t_pos)
        positions[pos_count++ % 128]={s.pos_boot_ms*.001,s.t_pos,
            {s.alt_rel,s.alt_msl,s.lat,s.lon,s.vn,s.ve,s.vd}};
    static_cast<FcTelemetry&>(ms)=s;
    last_publish=packet.published;
    pthread_mutex_unlock(&ms_mtx);
}

void fc_history_reset()
{
    pthread_mutex_lock(&ms_mtx);
    ms=MavState{};
    last_publish=0;
    imu_count=att_count=pos_count=0;
    pthread_mutex_unlock(&ms_mtx);
}

int fc_imu_window(unsigned epoch,uint32_t begin,uint32_t end,FcImuSample *out,int capacity)
{
    pthread_mutex_lock(&ms_mtx);
    int n=0;
    if (epoch==ms.sync_epoch && capacity>0 && end>begin) {
        // Идём назад до опоры начала, чтобы не просматривать всю историю на каждом кадре.
        for (unsigned i=0; i<imu_count && i<256; ++i) {
            const auto &v=inertial[(imu_count-1-i)%256];
            if (v.ms>end) continue;
            if (n==capacity || (n ? out[n-1].ms : end)-v.ms>100) { n=0; break; }
            out[n++]=v;
            if (v.ms<=begin) break;
        }
        if (n && out[n-1].ms>begin) n=0;
        for (int i=0;i<n/2;++i) {
            const auto tmp=out[i]; out[i]=out[n-1-i]; out[n-1-i]=tmp;
        }
    }
    pthread_mutex_unlock(&ms_mtx);
    return n;
}
