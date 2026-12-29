/** @file mav_sync_test.cpp
 * @brief Проверка TIMESYNC и ODOMETRY на ПК и Zero: фильтр и настоящий поток MAVLink через псевдо-UART.
 * Запуск: desktop/build/mav_sync_test. Плата не нужна.
 */
#include "../src/flight_controller/fc_client.h"
#include "../src/flight_controller/fc_history.h"
#include "../src/external_nav/odometry.h"
#include <stdio.h>
#include <string>
#include <sys/file.h>
#include "time_sync.h"
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>
#include <time.h>
#include <vector>
#include <algorithm>

/** @brief Завершить проверку при нарушении условия. @param ok условие @param msg описание. */
static void check(bool ok,const char *msg) { if (!ok) { fprintf(stderr,"FAIL %s\n",msg); exit(1); } }
/** @brief Часы теста, с. @return CLOCK_MONOTONIC. */
static double now() { timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec+t.tv_nsec*1e-9; }
/** @brief CRC MAVLink. @param c CRC @param b байт @return обновлённый CRC. */
static uint16_t crc(uint16_t c,uint8_t b) { uint8_t t=b^(uint8_t)c; t^=t<<4; return (c>>8)^((uint16_t)t<<8)^((uint16_t)t<<3)^(t>>4); }
/** @brief Послать пакет имитатора. @param fd UART @param id тип @param extra CRC_EXTRA @param p payload @param n длина @param comp компонент. */
static void send_packet(int fd,int id,int extra,const void *p,int n,int comp=1)
{
    uint8_t f[100]={253,(uint8_t)n,0,0,0,1,(uint8_t)comp,(uint8_t)id,0,0};
    memcpy(f+10,p,n); uint16_t c=65535;
    for(int i=1;i<n+10;++i) c=crc(c,f[i]); c=crc(c,extra);
    f[n+10]=c; f[n+11]=c>>8;
    check(write(fd,f,n+12)==n+12,"UART write");
}
/** @brief Проверить старт после DCM, привязку осей и сохранение угла при смене источника XY. */
static void check_heading()
{
    constexpr double rad=M_PI/180.;
    MavState m{};
    m.att_alignment=2;
    m.sync_valid=1;
    m.sync_epoch=7;
    OdometryHeading h{};
    // Данные неподвижного стенда могут сначала показывать готовность без готового курса.
    for (int i=0;i<=150;++i) {
        const double t=10+i*.04;
        m.att_used_boot_s=t;
        m.t_ekf=t;
        m.ekf_flags=i<65 ? 1024 : 167;
        m.yaw=i<100 ? 0 : 90*rad;
        const auto pose=odometry_pose(h,m,t,15*rad,5*rad);
        check(pose.valid==(i==150),"wait for stable EKF after yaw alignment");
    }
    check(fabs(h.offset/rad-80)<1.e-4,"offset includes gyro correction");
    m.ekf_flags=831;
    m.yaw=125*rad;
    m.att_used_boot_s=16.04;
    auto pose=odometry_pose(h,m,16.04,45*rad,5*rad);
    check(pose.valid && fabs(-pose.angles[2]/rad-120)<1.e-4,"fixed alignment despite yaw difference");
    m.t_ekf=11;
    check(!odometry_pose(h,m,16.04,0,0).valid,"stale EKF");
    m.t_ekf=16;
    m.ekf_flags=1025;
    check(!odometry_pose(h,m,16.04,0,0).valid,"uninitialized EKF despite attitude flag");
    m.ekf_flags=0;
    check(!odometry_pose(h,m,16.04,0,0).valid,"no EKF attitude");
    m.ekf_flags=167;
    check(odometry_pose(h,m,16.04,0,0).valid && fabs(h.offset/rad-80)<1.e-4,"keep offset after gap");
    ++m.sync_epoch;
    check(!odometry_pose(h,m,16.04,0,0).valid && !std::isfinite(h.offset),"new FC epoch");
    for (int i=0;i<=50;++i) {
        const double t=17+i*.04;
        m.t_ekf=m.att_used_boot_s=t;
        m.yaw=(i%2 ? 179.5 : -179.5)*rad;
        pose=odometry_pose(h,m,t,0,0);
    }
    check(pose.valid && fabs(h.offset/rad+179.5)<1.e-4,"stable across +/-180 degrees");
}

/** @brief Проверить координаты, поворот, отбраковку и байты на виртуальном UART.
 * @param fd Главная сторона PTY. @param epoch Эпоха часов.
 * @param bytes Остаток входящего потока MAVLink. */
static void check_odometry(int fd,unsigned epoch,std::vector<uint8_t> &bytes)
{
    OdometryState s{};
    MetricResult r{};
    MavState mav{};
    OdometryHeading heading{};
    mav.ekf_flags=167;
    mav.sync_valid=1;
    mav.sync_epoch=epoch;
    mav.att_alignment=2;
    mav.att_used_boot_s=10;
    for (int i=0;i<=50;++i) {
        mav.t_ekf=mav.att_used_boot_s=8+.04*i;
        r.pose=odometry_pose(heading,mav,mav.t_ekf,0,0);
    }
    check(r.pose.valid,"ready at north");
    check(!odometry_pose(heading,mav,10.1,0,0).valid,"old attitude");
    mav.sync_valid=0;
    check(!odometry_pose(heading,mav,10,0,0).valid,"no TIMESYNC");
    mav.sync_valid=1;
    r.pose=odometry_pose(heading,mav,10,1.67079633,.1);
    r.measured=true;
    r.reason="laser_confirmed";
    r.mode=TM_OK;
    r.laser_zero_valid=true;
    r.laser_zero_m=.3;
    OdometryPacket p{};
    const double start=now()-.14;
    for (int i=0;i<4;++i) {
        double t=i*.04;
        r.t=start+t;
        r.current_x=3+4*t;
        r.current_y=1+2*t;
        r.h=r.laser_vertical_m=2.3+.5*t;
        check(odometry_step(s,r,p)==(i>=2),"velocity warmup");
    }
    check(fabs(p.velocity[0]-4)<1e-5 && fabs(p.velocity[1]+2)<1e-5 &&
          fabs(p.velocity[2]+.5)<1e-5,"FRD velocity after 90 deg right turn");
    check(fabs(p.xyz[0]-1.24)<1e-5 && fabs(p.xyz[1]-3.48)<1e-5 &&
          fabs(p.xyz[2]+2.06)<1e-5 && fabs(p.q[0]-.70710678)<1e-5 &&
          fabs(p.q[3]-.70710678)<1e-5,"local FRD pose");
    for (int i=0;i<12;++i) {
        auto bad=r;
        auto history=s;
        bad.t+=.04;
        if (i==0) bad.mode=TM_LOST;
        if (i==1) bad.mode=TM_PRED;
        if (i==2) bad.reason="laser_unavailable";
        if (i==3) bad.measured=false;
        if (i==4) bad.pose.valid=false;
        if (i==5) bad.h=0;
        if (i==6) bad.t+=.25;
        if (i==7) ++bad.pose.epoch;
        if (i==8) bad.laser_zero_valid=false;
        if (i==9) bad.laser_zero_m=NAN;
        if (i==10) { bad.laser_zero_m=94.534; bad.laser_vertical_m=97; }
        if (i==11) bad.laser_vertical_m=.49;
        OdometryPacket unused{};
        check(!odometry_step(history,bad,unused) && history.count<=1,"invalid sample resets velocity");
    }
    // Рельеф меняет H, но при неизменной высоте контроллера Z и Vz должны остаться постоянными.
    {
        MavState fc=mav;
        fc.t_pos=9.99;
        fc.pos_alignment=1;
        fc.pos_used_boot_s=9.95;
        fc.alt_rel=-.75;
        auto grf=r;
        grf.laser_zero_valid=false;
        grf.laser_zero_m=NAN;
        grf.grf_confirmed=true;
        grf.laser_session=7;
        OdometryState history{};
        OdometryPacket packet{};
        for (int i=0;i<4;++i) {
            grf.t=10+i*.04;
            fc.att_used_boot_s=grf.t;
            grf.pose=odometry_pose(heading,fc,grf.t,0,0);
            grf.h=grf.laser_vertical_m=1.7+i*.03;
            check(odometry_step(history,grf,packet)==(i>=2),"GRF no zero");
        }
        check(fabs(packet.xyz[2]-.75)<1e-5 && fabs(packet.velocity[2])<1e-5,"GRF terrain");
        for (int i=0;i<3;++i) {
            auto bad=fc;
            if (i==0) bad.pos_used_boot_s=9.8;
            if (i==1) bad.pos_alignment=3;
            if (i==2) bad.alt_rel=NAN;
            grf.t=10.16;
            grf.pose=odometry_pose(heading,bad,grf.t,0,0);
            check(grf.pose.valid && !odometry_step(history,grf,packet) && !history.count,
                  "GRF needs fresh relative altitude");
        }
    }
    // Проверяем знаки по отдельности. Положительный поворот на 30° вокруг X или Y.
    for (int axis=0;axis<2;++axis) {
        mav.roll=axis==0 ? .52359878f : 0;
        mav.pitch=axis==1 ? .52359878f : 0;
        auto tilted=r;
        tilted.pose=odometry_pose(heading,mav,10,0,0);
        tilted.t+=.04;
        auto history=s;
        OdometryPacket turn{};
        check(odometry_step(history,tilted,turn) && fabs(turn.q[0]-.96592583)<1e-5 &&
              fabs(turn.q[1+axis]-.25881905)<1e-5,"roll and pitch FRD signs");
    }
    // Ошибки доставляем отдельно, чтобы их проверил сам процесс-владелец UART.
    for (int i=0;i<5;++i) {
        auto bad=p;
        if (i==0) bad.us-=300000;
        if (i==1) bad.us+=1000000;
        if (i==2) ++bad.epoch;
        if (i==3) bad.q[1]=1;
        if (i==4) bad.velocity[0]=NAN;
        check(fc_send_odometry(bad),"IPC reject test");
        usleep(10000);
    }
    check(fc_send_odometry(p),"IPC odometry");
    usleep(15000);
    check(fc_send_odometry(p),"IPC duplicate");
    unsigned seen=0;
    const double deadline=now()+.18;
    while (now()<deadline) {
        uint8_t data[512];
        int n=read(fd,data,sizeof(data));
        if (n>0) bytes.insert(bytes.end(),data,data+n);
        while (bytes.size()>=12) {
            check(bytes[0]==253,"MAVLink 2 header");
            const size_t len=bytes[1]+12;
            if (bytes.size()<len) break;
            if (bytes[7]==75 && bytes[8]==1) {
                check(len==244 && bytes[5]==1 && bytes[6]==197 && !bytes[9],"ODOMETRY header");
                uint16_t c=65535;
                for (size_t i=1;i<len-2;++i) c=crc(c,bytes[i]);
                c=crc(c,91);
                check(bytes[len-2]==(c&255) && bytes[len-1]==(c>>8),"ODOMETRY CRC");
                const uint8_t *b=bytes.data()+10;
                check(!memcmp(b,&p.us,8) && !memcmp(b+8,p.xyz,12) && !memcmp(b+20,p.q,16) &&
                      !memcmp(b+36,p.velocity,12) && b[228]==20 && b[229]==12 && b[230]==p.reset &&
                      b[231]==2,"ODOMETRY payload");
                if (getenv("VO_DUMP_ODOMETRY")) {
                    printf("ODOM_HEX ");
                    for (size_t i=0;i<len;++i) printf("%02x",bytes[i]);
                    puts("");
                }
                ++seen;
            }
            bytes.erase(bytes.begin(),bytes.begin()+len);
        }
        usleep(1000);
    }
    check(seen==1,"only one valid ODOMETRY");
    puts("PASS: MetricResult -> ODM1 -> flight_controller -> MAVLink 331 on PTY");
}
/** @brief Проверить задержку на подъёме 1 м/с, совмещение с экспозицией и разрывы давления. */
static void check_barometer()
{
    fc_history_reset();
    FcPacket packet{};
    auto &s=packet.data;
    s.sync_valid=1;
    s.sync_offset=10;
    MavState m{};
    auto push=[&](int ms,double h,bool gap=false) {
        packet.published=now();
        s.baro_ms=20000+ms;
        s.t_baro=10.5+ms*.001;
        s.pressure_hpa=1013.25*pow(1.-h/44330.,1./.190294957);
        fc_history_accept(packet,gap);
        fc_frame(&m,10.+ms*.001);
    };
    push(0,0);
    check(!m.baro_series,"baro needs a pair");
    push(40,1);
    check(m.baro_series && fabs(m.baro_height_m-.487)<.001,"light pressure smoothing");
    fc_frame(&m,10.02);
    check(fabs(m.baro_height_m-.243)<.001 && fabs(m.baro_used_boot_s-20.02)<1e-7,"baro interpolation");
    BodyDelta interval{};
    VisionDeltaPacket delta{};
    for (int i=2;i<=50;++i) {
        push(i*40,.96+i*.04);
        if (i<45) continue;
        // Изменение давления при неизменной дальности не должно создавать скорость.
        MetricResult r{};
        r.t=10.+i*.04;
        r.laser_session=1;
        r.grf_confirmed=r.measured=true;
        r.reason="laser_confirmed";
        r.mode=TM_OK;
        r.laser_vertical_m=r.h=r.end_height=1.5;
        r.step_x=r.step_y=0;
        m.att_alignment=m.ekf_flags=1;
        m.att_used_boot_s=r.t+m.sync_offset;
        m.t_ekf=r.t;
        r.pose=body_pose(m,r.t,0,.9f);
        body_delta_add(interval,r);
    }
    check(body_delta_take(interval,delta) && delta.dt_us==200000 &&
          fabs(delta.position[2])<1e-6,"pressure ramp does not move laser Z");
    const double lag_ms=(2.96-m.baro_height_m)*1000;
    check(fabs(lag_ms-42.2)<.5,"baro lag on ramp");
    const unsigned series=m.baro_series;
    fc_frame(&m,12.15);
    check(!m.baro_series,"pressure expired");
    push(2200,4);
    check(!m.baro_series,"no pressure across gap");
    push(2240,4);
    check(m.baro_series && m.baro_series!=series && fabs(m.baro_height_m-4)<.001,"new reference after gap");
    push(2280,20);
    check(!m.baro_series,"reject pressure jump");
    push(2320,20,true);
    check(!m.baro_series,"reset on IPC loss");
    push(2360,20);
    check(m.baro_series,"baro reinitialized");
    ++s.sync_epoch;
    push(2400,20);
    check(!m.baro_series,"baro reset on new clock");
    fc_history_reset();
    printf("PASS: barometer 25 Hz, 1 m/s ramp, filter lag %.2f ms\n",lag_ms);
}

/** @brief Проверить относительные шаги без начального курса, знаки FRD и сбросы. */
static void check_body()
{
    BodyDelta s{};
    VisionDeltaPacket p{};
    MavState m{};
    m.sync_valid=m.att_alignment=1;
    m.ekf_flags=1;
    m.yaw=NAN; // В передатчике приращений глобальный курс не нужен.
    MetricResult r{};
    r.laser_session=1;
    r.grf_confirmed=r.measured=true;
    r.reason="laser_confirmed";
    r.mode=TM_OK;
    r.laser_vertical_m=r.h=r.end_height=1.5;
    r.step_x=r.step_y=0;
    r.t=10;
    auto add=[&](double deg) {
        r.t+=.04;
        m.att_used_boot_s=m.t_ekf=r.t;
        r.pose=body_pose(m,r.t,deg*M_PI/180.,.8f);
        body_delta_add(s,r);
    };
    add(179);
    check(!body_delta_take(s,p),"first exposure is origin");
    r.step_y=-1;
    add(180);
    r.step_y=0;
    r.end_height=1.6;
    add(-179);
    check(body_delta_take(s,p) && p.dt_us==80000 && fabs(p.angle[2]-2*M_PI/180.)<1e-5 &&
          fabs(p.position[0]-cos(M_PI/180.))<1e-5 && fabs(p.position[1]+sin(M_PI/180.))<1e-5 &&
          fabs(p.position[2]+.1)<1e-5,"turn across north, current FRD and climb");
    check(!body_delta_take(s,p),"no double integration");
    r.laser_vertical_m=1.55; // Среднее за шаг не должно подменять дальность на экспозиции.
    add(-179);
    check(body_delta_take(s,p) && fabs(p.position[2])<1e-6,"same laser endpoints without pressure");
    add(0);
    check(!body_delta_take(s,p),"abrupt orientation reset");
    for (int i=0;i<12;++i) {
        auto bad=r;
        bad.t+=.04;
        if (i==0) bad.measured=false;
        if (i==1) bad.mode=TM_PRED;
        if (i==2) bad.step_x=NAN;
        if (i==3) ++bad.pose.epoch;
        if (i==4) ++bad.laser_session;
        if (i==5) bad.reason="laser_rejected";
        if (i==6) bad.t+=.3;
        if (i==7) bad.pose.valid=false;
        if (i==8) bad.end_height=NAN;
        if (i==9) bad.end_height=.1;
        if (i==10) bad.grf_confirmed=false;
        if (i==11) bad.laser_vertical_m=NAN;
        auto h=s;
        body_delta_add(h,bad);
        check(!body_delta_take(h,p),"no bridge across invalid interval");
    }
    m.roll=.1;
    r.end_height=1.5;
    r.step_x=.2;
    add(0);
    check(body_delta_take(s,p) && fabs(p.angle[0]-.1)<1e-6 &&
          fabs(p.position[1]-.2*cos(.1)-.1*sin(.1))<1e-6 &&
          fabs(p.position[2]+.2*sin(.1)-.1*cos(.1))<1e-6,"right step and descent with roll");
    // Один и тот же физический шаг при произвольном выборе осей локального трека.
    m.roll=0;
    m.pitch=.15;
    for (double deg : {0.,90.,-110.}) {
        s={};
        add(deg);
        const double a=deg*M_PI/180.;
        r.step_x=.3*std::sin(a)+.1*std::cos(a);
        r.step_y=.3*std::cos(a)-.1*std::sin(a);
        add(deg);
        check(body_delta_take(s,p) && fabs(p.position[0]-.3*cos(.15))<1e-6 &&
              fabs(p.position[1]-.1)<1e-6 && fabs(p.position[2]-.3*sin(.15))<1e-6,
              "same FRD delta for any local heading with pitch");
    }
    check(!body_pose(m,r.t+.1,0,1).valid,"reject stale attitude");
    m.ekf_flags=1024;
    check(!body_pose(m,r.t,0,1).valid,"reject uninitialized attitude");
}

static BodyDelta stream_delta{}; ///< Накопление шагов в тесте корпуса.
static OdometryState stream_history{}; ///< История скорости тестового трека.
static OdometryPacket stream_packet{}; ///< Последняя поза в выдаче одного лазерного ответа.
static bool stream_ready; ///< Последняя поза пригодна.

/** @brief Передать на выход тот же отложенный результат, что получает бортовой VO.
 * @param r Решение с меткой экспозиции. */
static void collect_step(const MetricResult &r)
{
    if (std::isfinite(r.pose.response)) body_delta_add(stream_delta,r);
    else stream_ready=odometry_step(stream_history,r,stream_packet);
}

/** @brief Проверить путь от наклонного луча до пакета без давления и повторного сглаживания. */
static void check_laser_delta()
{
    MetricTrack track(100,false,true,MetricTrack::PHASE,MetricTrack::GRF_ABSOLUTE);
    stream_delta={};
    M01History laser{};
    MavState m{};
    m.sync_valid=m.att_alignment=m.ekf_flags=m.sync_epoch=1;
    m.roll=m.pitch=M_PI/6;
    VisionDeltaPacket p{};
    for (int i=0;i<=18;++i) {
        const double t=10.+.04*i;
        // Датчик на 8,33 Гц. После четырёх ответов увеличиваем дальность на 100 мм.
        if (i%3==0) {
            const uint64_t seq=laser.count+1;
            laser.samples[laser.count++]={t,i<12 ? 4000 : 4100,1,seq};
        }
        m.att_used_boot_s=m.t_ekf=t;
        const MetricFrame f{i,TM_OK,t,0,0,NAN,1,true,false,t,
                            metric_beam_down(m.roll,m.pitch),body_pose(m,t,0,1)};
        track.update(f,laser,collect_step);
        const bool sent=body_delta_take(stream_delta,p);
        if (i<12) continue;
        check(sent==(i%3==0),"one delta per laser interval");
        if (!sent) continue;
        // 100 мм вдоль луча дают 75 мм по вертикали. Фильтр делит ступень на 75% и 25%.
        const double down=-.075*(i==12 ? .75 : i==15 ? .25 : 0.);
        check(p.dt_us==120000 && fabs(p.position[0]+.5*down)<1e-6 &&
              fabs(p.position[1]-.5*cos(M_PI/6)*down)<1e-6 &&
              fabs(p.position[2]-.75*down)<1e-6,"tilted filtered laser to FRD");
    }
}

/** @brief Проверить выдачу при камере 25 Гц, дальномере 5 Гц и пропадании отражения.
 * @param fd Имитатор UART. @param epoch Эпоха контроллера. @param bytes Остаток потока.
 * @param grf Проверить GRF-500 без стартового нуля вместо JC02.
 * @param body Передавать приращения в корпусе вместо координат. */
static void check_stream(int fd,unsigned epoch,std::vector<uint8_t> &bytes,bool grf,bool body=false)
{
    MetricTrack track(100,false,true,MetricTrack::PHASE,grf ? MetricTrack::GRF_ABSOLUTE : MetricTrack::VERIFIED);
    stream_history={};
    stream_delta={};
    GroundDelta ground{};
    VisionDeltaPacket delta{};
    M01History laser{};
    OdometryHeading heading{};
    MavState fc{};
    fc.ekf_flags=167;
    fc.sync_valid=1;
    fc.sync_epoch=epoch;
    fc.att_alignment=fc.pos_alignment=2;
    fc.yaw=grf ? M_PI/2 : -M_PI/2;
    fc.alt_rel=.5;
    const double base=now();
    unsigned seen=0;
    uint64_t first=0,last=0;
    double max_age=0;
    // После подъёма на 0,5 м масштаб 0,8 м при фокусе 100 px даёт 1 м/с за шаг 5 px.
    for (int i=-60;i<=60;++i) {
        const double t=base+.04*i;
        if (i>0) {
            const double wait=t-now();
            if (wait>0) usleep((useconds_t)(wait*1e6));
        }
        if (i%5==0) {
            const int mm=i>=55 ? -1 : grf ? (i< -20 ? -1 : 800) : 300+20*std::clamp(i+35,0,25);
            const uint64_t seq=laser.count+1;
            laser.samples[laser.count++]={t,mm,1,seq};
            if (i>0) {
                uint8_t hb[9]={}; hb[4]=2; hb[5]=3;
                send_packet(fd,0,50,hb,9);
                uint8_t att[28]={};
                uint32_t stamp=(uint32_t)((now()+10)*1000);
                memcpy(att,&stamp,4);
                send_packet(fd,30,39,att,28);
            }
        }
        stream_ready=false;
        fc.t_pos=fc.t_ekf=fc.att_used_boot_s=fc.pos_used_boot_s=t;
        const MetricPose pose=body ? body_pose(fc,t,0,.85f) : odometry_pose(heading,fc,t,0,0);
        const MetricFrame frame{i+60,TM_OK,t,0,-5.*i,.5,epoch,true,false,t,1.,pose};
        track.update(frame,laser,collect_step);
        if (body) stream_ready=body_delta_frame(stream_delta,ground,frame,fc,delta);
        if (i<=0) continue;
        const bool expected=i%5==0 && i<=50;
        check(stream_ready==expected,"laser cadence and dropout");
        if (stream_ready && body) {
            check(delta.dt_us==200000 && fabs(delta.position[0]-.2)<1e-5 &&
                  fabs(delta.position[1])+fabs(delta.position[2])<1e-5 &&
                  fabs(delta.confidence-85)<1e-4,"five optical steps, 1 m/s forward");
            if (i==5) {
                auto bad=delta;
                bad.dt_us=0;
                check(fc_send_delta(bad),"zero interval");
                bad=delta;
                bad.position[0]=NAN;
                check(fc_send_delta(bad),"invalid delta");
            }
            check(fc_send_delta(delta),"IPC body delta");
            if (i==5) check(fc_send_delta(delta),"duplicate delta");
        } else if (stream_ready) {
            const int sign=grf ? 1 : -1;
            check(fabs(stream_packet.xyz[0])<1e-5 && stream_packet.xyz[1]*sign>0 &&
                  fabs(stream_packet.q[0]-.70710678)<1e-5 &&
                  fabs(stream_packet.q[3]*sign-.70710678)<1e-5,"east/west position and quaternion");
            check(fabs(stream_packet.xyz[2]+.5)<1e-5,"relative Z, absolute scale");
            check(fabs(stream_packet.velocity[0]-1)<1e-5 && fabs(stream_packet.velocity[1])<1e-5 &&
                  fabs(stream_packet.velocity[2])<1e-5,"forward metric speed");
            check(fc_send_odometry(stream_packet),"IPC stream");
        }
        const double deadline=now()+(expected?.10:.001);
        const unsigned before=seen;
        do {
            uint8_t data[512];
            int n=read(fd,data,sizeof(data));
            if (n>0) bytes.insert(bytes.end(),data,data+n);
            while (bytes.size()>=12) {
                check(bytes[0]==253,"stream header");
                size_t len=bytes[1]+12;
                if (bytes.size()<len) break;
                // При двух сериях стенд должен поддерживать часы, как реальный контроллер.
                if (bytes[7]==111 && len>=28) {
                    int64_t reply[2]={(int64_t)((now()+10)*1e9),0};
                    memcpy(&reply[1],bytes.data()+18,8);
                    send_packet(fd,111,34,reply,16);
                }
                if (bytes[7]==3 && bytes[8]==43) {
                    check(body && len==56 && !bytes[9] && bytes[5]==1 && bytes[6]==197,
                          "VISION_POSITION_DELTA header");
                    const uint8_t *b=bytes.data()+10;
                    check(!memcmp(b,&delta.us,8) && !memcmp(b+8,&delta.dt_us,8) &&
                          !memcmp(b+16,delta.angle,12) && !memcmp(b+28,delta.position,12) &&
                          !memcmp(b+40,&delta.confidence,4),"VISION_POSITION_DELTA payload");
                    uint16_t c=65535;
                    for (size_t j=1;j<len-2;++j) c=crc(c,bytes[j]);
                    c=crc(c,106);
                    check(!memcmp(b+44,&c,2),"delta CRC");
                    if (getenv("VO_DUMP_ODOMETRY")) {
                        printf("DELTA_HEX ");
                        for (size_t j=0;j<len;++j) printf("%02x",bytes[j]);
                        puts("");
                    }
                    if (!seen) first=delta.us;
                    last=delta.us;
                    max_age=fmax(max_age,now()*1000-last*.001);
                    ++seen;
                }
                if (bytes[7]==75 && bytes[8]==1) {
                    check(!body,"no simultaneous ODOMETRY");
                    check(len==244 && bytes[4]==seen+(grf ? 11 : 1),"ODOMETRY stream sequence");
                    uint64_t us;
                    memcpy(&us,bytes.data()+10,8);
                    check(us==stream_packet.us && (!last || us-last==200000),"exposure time");
                    if (!seen) first=us;
                    last=us;
                    max_age=fmax(max_age,now()*1000-us*.001);
                    ++seen;
                }
                bytes.erase(bytes.begin(),bytes.begin()+len);
            }
            if (!expected || seen!=before) break;
            usleep(500);
        } while (now()<deadline);
        check(seen==before+expected,"one packet per good range reading");
    }
    check(seen==10 && last-first==1800000,"5 Hz stream");
    printf("PASS: %s, %u %s at 5 Hz, max PTY age %.2f ms, no output on laser loss\n",
           grf ? "GRF-500" : "JC02",seen,body?"VISION_POSITION_DELTA":"ODOMETRY",max_age);
}

/** @brief Проверить стоянку без лазера на том же UART после передачи обычных шагов.
 * @param fd Порт имитатора. @param epoch Эпоха контроллера. @param bytes Остаток потока.
 * @param jitter Воспроизвести дрожание, затем арминг при неизменном ON_GROUND. */
static void check_ground(int fd,unsigned epoch,std::vector<uint8_t> &bytes,bool jitter)
{
    BodyDelta body{};
    GroundDelta g{};
    MavState m{};
    m.sync_epoch=epoch;
    m.ekf_flags=m.sync_valid=m.att_alignment=1;
    m.acc[2]=-9.81f;
    m.sync_offset=10;
    const double base=now();
    unsigned seen=0;
    for (int i=0;i<=55;++i) {
        const double t=base+.04*i;
        const double wait=t-now();
        if (wait>0) usleep((useconds_t)(wait*1e6));
        m.att_used_boot_s=t+10;
        m.imu_ms=(uint32_t)((t+10)*1000);
        m.t_ekf=m.t_imu=t;
        if (i%2==0) {
            if (jitter) {
                uint8_t hb[9]={0,0,0,0,2,3,0,3,3};
                if (i>=22) hb[6]=128;
                send_packet(fd,0,50,hb,9);
                hb[6]=0;
                send_packet(fd,0,50,hb,9,42);
            }
            uint8_t att[28]={};
            memcpy(att,&m.imu_ms,4);
            send_packet(fd,30,39,att,sizeof(att));
            // После взлёта чужой компонент продолжает сообщать о стоянке.
            uint8_t status[2]={0,1};
            send_packet(fd,245,130,status,2,42);
            status[1]=(!jitter && i>=22 && i<32) ? 2 : 1;
            if (jitter || i<=36) send_packet(fd,245,130,status,2);
        }
        MetricFrame f{i,TM_OK,t,0,0,NAN,epoch,true,false};
        if (jitter && i>=2) f.px=(i%2) ? 2 : -2;
        f.pose=body_pose(m,t,0,.85f);
        VisionDeltaPacket p{};
        const bool ready=body_delta_frame(body,g,f,m,p);
        check(ready==(i>=10 && i%5==0),"ground cadence");
        if (ready) {
            check(p.version==(jitter ? DISARMED_GROUND_VERSION : GROUND_VERSION) &&
                  p.dt_us==200000,"ground interval");
            check(fc_send_delta(p),"ground candidate IPC");
        }
        const double deadline=now()+.025;
        do {
            uint8_t data[512];
            const int n=read(fd,data,sizeof(data));
            if (n>0) bytes.insert(bytes.end(),data,data+n);
            while (bytes.size()>=12) {
                const size_t len=bytes[1]+12;
                if (bytes.size()<len) break;
                if (bytes[7]==111 && len>=28) {
                    int64_t reply[2]={(int64_t)((now()+10)*1e9),0};
                    memcpy(&reply[1],bytes.data()+18,8);
                    send_packet(fd,111,34,reply,16);
                }
                if (bytes[7]==3 && bytes[8]==43) {
                    check(len==56 && seen<4,"no zero after takeoff or stale status");
                    const auto *b=bytes.data()+10;
                    check(ready && !memcmp(b,&p.us,8) && !memcmp(b+8,&p.dt_us,8),"ground timestamps");
                    for (int j=16;j<40;++j) check(!b[j],"zero motion");
                    ++seen;
                }
                bytes.erase(bytes.begin(),bytes.begin()+len);
            }
            if (!ready) break;
            usleep(500);
        } while (now()<deadline);
        // Вторая стоянка с 32-го кадра. На 40-м статус ещё свежий, на 45-м уже просрочен.
        if (i==20) check(seen==3,"three consecutive ground packets");
        if (i==35) check(seen==3,"no bridge across takeoff");
        if (i==40) check(seen==(jitter ? 3u : 4u),"ground resumed only if allowed");
    }
    if (jitter) {
        check(seen==3,"reject jitter when armed, even with foreign heartbeat");
        return;
    }
    check(seen==4,"no stale ground status");
    for (int fault=0;fault<10;fault++) {
        GroundDelta test{};
        for (int i=0;i<=10;i++) {
            const double t=base+3+.04*i;
            auto sample=m;
            sample.att_used_boot_s=t+10;
            sample.imu_ms=(uint32_t)((t+10)*1000);
            sample.t_imu=sample.t_ekf=t;
            MetricFrame f{i,TM_OK,t,0,0,NAN,epoch,true,false};
            f.pose=body_pose(sample,t,0,.85f);
            if (fault==7) f.px=i*2;
            if (fault>=8 && i>=2) f.px=(i%2) ? 2 : -2;
            if (i==9) {
                if (fault==0) f.px=10;
                if (fault==1) sample.acc[2]=-12;
                if (fault==2) sample.gyro[0]=.2;
                if (fault==3) sample.imu_ms-=200;
                if (fault==4) f.mode=TM_LOST;
                if (fault==5) f.pose.valid=false;
                if (fault==6) f.pose.epoch++;
                if (fault==8) sample.gyro[1]=.03;
                if (fault==9) sample.acc[2]=-10.4;
            }
            VisionDeltaPacket p{};
            check(!body_delta_frame(body,test,f,sample,p),"interrupted standstill");
        }
    }
    puts("PASS: ground delta 5 Hz, motion, takeoff, foreign and stale status");
}

/** @brief Проверить фильтр и обмен через UART. @return код проверки. */
int main()
{
    check_heading();
    check_barometer();
    check_body();
    check_laser_delta();
    TimeSync s={}; double off=0,rtt=0;
    check(!time_sync_estimate(s,1,off,rtt),"initial invalid");
    for(int i=1;i<=3;++i) { s.pending=(int64_t)i*1000000000; check(time_sync_reply(s,s.pending,(int64_t)((i+10.005)*1e9),i+.01),"reply"); }
    check(time_sync_estimate(s,3.02,off,rtt)&&fabs(off-10)<1e-6,"offset sign");
    check(!time_sync_reply(s,3000000000LL,1,3.03),"duplicate");
    check(!time_sync_estimate(s,9,off,rtt),"stale");
    s.pending=10000000000LL;
    check(!time_sync_reply(s,s.pending,20000000000LL,10.2),"high RTT");
    s.pending=11000000000LL;
    check(!time_sync_reply(s,s.pending+1,21000000000LL,11.01),"foreign echo");
    check(time_sync_reply(s,s.pending,1000000000LL,11.01),"reboot reply");
    check(s.epoch==1&&!time_sync_estimate(s,11.02,off,rtt),"reboot invalidates");

    int fd=posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK);
    check(fd>=0&&grantpt(fd)==0&&unlockpt(fd)==0,"PTY open");
    char directory[]="/tmp/vo-fc-test-XXXXXX";
    check(mkdtemp(directory)!=nullptr,"record directory");
    std::string uart=std::string(directory)+"/uart";
    check(symlink(ptsname(fd),uart.c_str())==0,"uart link");
    setenv("VO_NO_LIVE","1",1);
    setenv("VO_RECORD_IMU","1",1);
    setenv("VO_ODOMETRY_EKF","1",1);
    setenv("VO_BODY_DELTA","1",1);
    check(fc_start(uart.c_str(),115200,-1,1,directory)==0,"start IPC client");
    std::vector<uint8_t> bytes;
    double begin=now(), last=0; MavState state={};
    bool ekf_requested=false, ground_requested=false, baro_requested=false;
    while(now()-begin<6 && !state.sync_valid) {
        double t=now();
        if(t-last>.02) {
            uint8_t hb[9]={}; hb[4]=1; hb[5]=3; send_packet(fd,0,50,hb,9);
            // На реальном порту статус может появиться только после запроса от Zero.
            if (ekf_requested) {
                uint8_t ekf[22]={};
                ekf[20]=167;
                send_packet(fd,193,71,ekf,21); // MAVLink 2 обрезает последние нули.
                ekf[21]=4;
                send_packet(fd,193,71,ekf,22,42);
            }
            uint8_t att[28]={}; uint32_t boot=(uint32_t)((t+10)*1000); memcpy(att,&boot,4);
            if (baro_requested) {
                uint8_t pressure[14]={};
                memcpy(pressure,&boot,4);
                for (const float value : {980.f,NAN,1013.25f}) {
                    memcpy(pressure+4,&value,4);
                    send_packet(fd,29,115,pressure,sizeof(pressure),value==980.f ? 42 : 1);
                }
            }
            float roll=.25f; memcpy(att+4,&roll,4); send_packet(fd,30,39,att,28);
            float bad = NAN;
            memcpy(att+4,&bad,4);
            send_packet(fd,30,39,att,28);
            uint8_t hud[20]={};
            bad = INFINITY;
            memcpy(hud+8,&bad,4);
            send_packet(fd,74,20,hud,20);
            uint8_t imu[22]={};
            int16_t az=-1000, gx=500;
            memcpy(imu,&boot,4); memcpy(imu+8,&az,2); memcpy(imu+10,&gx,2);
            send_packet(fd,26,170,imu,sizeof(imu));
            uint8_t pos[28]={}; memcpy(pos,&boot,4); send_packet(fd,33,104,pos,28);
            uint8_t gps[30]={};
            uint64_t gps_time=1700000000000000ULL;
            int32_t lat=473000000,lon=192000000,alt=125000;
            memcpy(gps,&gps_time,8); memcpy(gps+8,&lat,4); memcpy(gps+12,&lon,4); memcpy(gps+16,&alt,4);
            gps[28]=1; gps[29]=8; send_packet(fd,24,24,gps,30);
            gps[28]=3; send_packet(fd,24,24,gps,30);
            last=t;
        }
        uint8_t data[256]; int n=read(fd,data,sizeof(data));
        if(n>0) bytes.insert(bytes.end(),data,data+n);
        while(bytes.size()>=12) {
            if(bytes[0]!=253) { bytes.erase(bytes.begin()); continue; }
            size_t len=bytes[1]+12; if(bytes.size()<len) break;
            if (bytes[7]==76 && len==45) {
                float id,period;
                uint16_t cmd;
                memcpy(&id,bytes.data()+10,4);
                memcpy(&period,bytes.data()+14,4);
                memcpy(&cmd,bytes.data()+38,2);
                if (cmd==511 && id==193 && period==500000) ekf_requested=true;
                if (cmd==511 && id==245 && period==100000) ground_requested=true;
                if (cmd==511 && id==29 && period==40000) baro_requested=true;
            }
            if(bytes[7]==111) {
                int64_t payload[2]={(int64_t)((now()+10)*1e9),0};
                memcpy(&payload[1],bytes.data()+18,8);
                send_packet(fd,111,34,payload,16,42); // чужой компонент не меняет часы
                send_packet(fd,111,34,payload,16);
            }
            bytes.erase(bytes.begin(),bytes.begin()+len);
        }
        usleep(1000); fc_latest(&state);
    }
    check(state.sync_valid,"real UART sync");
    check(ekf_requested,"request EKF_STATUS_REPORT at 2 Hz");
    check(ground_requested,"request EXTENDED_SYS_STATE at 10 Hz");
    check(baro_requested,"request SCALED_PRESSURE at 25 Hz");
    check(state.ekf_flags==167 && state.t_ekf>begin,"EKF status from selected component");
    check(!state.t_hud && isfinite(state.roll),"invalid HUD/ATT discarded");
    check(fabs(state.sync_offset-10)<.02 && state.sync_rtt<.1,"UART clock offset");
    check(state.att_boot_ms && state.pos_boot_ms && fabs(state.roll+.25)<1e-6,"source stamps");
    FcImuSample samples[16];
    int count=fc_imu_window(state.sync_epoch,state.imu_ms-75,state.imu_ms,samples,16);
    check(count>=2 && fabs(samples[0].acc[2]+9.80665)<.0001 && samples[count-1].gyro[0]==.5f,"IMU units and history");
    check(!fc_imu_window(state.sync_epoch,state.imu_ms,state.imu_ms+200,samples,16),"stale IMU");
    MavState matched={}; double capture=now()-.05;
    fc_frame(&matched,capture);
    check(matched.sync_valid && matched.att_alignment==2,"capture interpolation");
    check(matched.baro_series && fabs(matched.baro_height_m)<1e-6,"pressure from selected autopilot");
    check(fabs(matched.att_used_boot_s-capture-matched.sync_offset)<1e-6,"capture timestamp");
    fc_frame(&matched,now()-20);
    check(matched.att_alignment==3 && matched.t_att==0,"no data for old frame");
    // Даже при открытом UART прежние углы и позиция перестают подходить к текущему кадру.
    usleep(650000);
    fc_frame(&matched,now());
    check(!matched.t_att && !matched.t_pos,"silent UART has no current aligned sample");
    int competing=open(uart.c_str(),O_RDWR|O_NOCTTY);
    check(competing>=0 && flock(competing,LOCK_EX|LOCK_NB)<0,"single UART owner");
    close(competing);

    check_odometry(fd,state.sync_epoch,bytes);
    check_stream(fd,state.sync_epoch,bytes,false);
    check_stream(fd,state.sync_epoch,bytes,true);
    check_stream(fd,state.sync_epoch,bytes,true,true);
    check_ground(fd,state.sync_epoch,bytes,false);
    check_ground(fd,state.sync_epoch,bytes,true);
    unsigned epoch=state.sync_epoch;
    close(fd);
    double deadline=now()+1;
    do { usleep(5000); fc_latest(&state); } while (state.t_att && now()<deadline);
    check(!state.t_att && !state.t_pos && !state.sync_valid,"lost process clears telemetry");
    fd=posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK);
    check(fd>=0 && !grantpt(fd) && !unlockpt(fd),"replacement PTY");
    check(unlink(uart.c_str())==0 && !symlink(ptsname(fd),uart.c_str()),"reconnect UART");
    deadline=now()+6;
    do {
        uint8_t hb[9]={}; hb[4]=1; hb[5]=3; send_packet(fd,0,50,hb,9);
        uint8_t att[28]={}; uint32_t boot=1234; memcpy(att,&boot,4); send_packet(fd,30,39,att,28);
        usleep(30000); fc_latest(&state);
    } while (!state.t_att && now()<deadline);
    check(state.att_boot_ms==1234 && state.sync_epoch>epoch && !state.t_pos && !state.sync_valid,
          "restarted owner, clean epoch");
    fc_stop();
    close(fd);
    char line[1024];
    std::string log_path=std::string(directory)+"/mav.csv";
    FILE *log=fopen(log_path.c_str(),"r");
    check(log!=nullptr,"mav.csv");
    int headers=0; bool got_sync=false, got_new=false;
    while(fgets(line,sizeof(line),log)) {
        if(strstr(line,"source_us")) ++headers;
        if(strstr(line,",SYNC,")) got_sync=true;
        if(strstr(line,",1234000,boot,")) got_new=true;
    }
    check(headers==1 && got_sync && got_new,"appended audit from both epochs");
    fclose(log);
    std::string gps_path=std::string(directory)+"/gps_track.csv";
    log=fopen(gps_path.c_str(),"r"); check(log!=nullptr,"gps_track.csv");
    check(fgets(line,sizeof(line),log) && strstr(line,"source_clock"),"GPS header");
    int fixes=0;
    while(fgets(line,sizeof(line),log)) {
        check(strstr(line,",utc,47.3000000,19.2000000,125.000,3,8")!=nullptr,"GPS fix and units");
        ++fixes;
    }
    check(fixes>0,"GPS track");
    fclose(log);
    unlink((std::string(directory)+"/imu.csv").c_str());
    unlink(gps_path.c_str()); unlink(log_path.c_str()); unlink(uart.c_str()); rmdir(directory);
    puts("PASS: UART -> flight_controller -> FC04 -> frame; GPS, restart, exclusivity, log append");
    return 0;
}
