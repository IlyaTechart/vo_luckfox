/** @file phase_inertial_test.cpp
 * @brief Проверка осей FRD и переключения оптика/IMU при пропуске кадров и телеметрии. Запуск через CTest.
 */
#include "../src/vo_phase/inertial_core.h"
#include "../src/vo_phase/inertial_track.h"
#include "../src/flight_controller/fc_history.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

/** @brief Прервать тест при ошибке. @param ok Условие. @param why Что проверяем. */
static void check(bool ok,const char *why)
{
    if (!ok) { std::fprintf(stderr,"%s\n",why); std::exit(1); }
}

/** @brief Проверить гравитацию, локальный курс и прохождение интервала при отсутствии камеры.
 * @return Код результата.
 */
int main()
{
    float angles[]={0,.3f,1.5707963f}, xy[2]={}, gyro[3]={};
    float acc[]={-9.81f*std::sin(angles[1]),0,-9.81f*std::cos(angles[1])};
    inertial_seed(0,angles,0,0,10);
    for (unsigned ms=40;ms<=1000;ms+=40) inertial_predict(ms,acc,gyro);
    check(inertial_correct(nullptr,10,0,0,0,xy) && std::hypot(xy[0],xy[1])<.001,"tilted rest");
    angles[1]=0; acc[0]=1; acc[2]=-9.81f;
    inertial_seed(0,angles,0,0,10);
    for (unsigned ms=40;ms<=1000;ms+=40) inertial_predict(ms,acc,gyro);
    check(inertial_correct(nullptr,10,0,0,0,xy) && std::abs(xy[1]-.5)<.001 && std::abs(xy[0])<.001,"body X -> track Y");

    MetricResult raw,out;
    raw.h=10; raw.pose.valid=true; raw.pose.epoch=1;
    for (unsigned ms=1000;ms<=1760;ms+=40) {
        if (ms<=1440 || ms>=1720) {
            FcPacket packet{};
            packet.data.t_imu=ms*.001; packet.data.imu_ms=ms; packet.data.acc[2]=-9.81f;
            packet.data.sync_epoch=1; packet.published=packet.data.t_imu;
            fc_history_accept(packet,false);
        }
        if (ms>1080 && ms<1320) continue; // Камера пропустила пять экспозиций, IMU продолжает работать.
        raw.frame++; raw.pose.att_ms=raw.pose.ms=ms; raw.t=ms*.001;
        raw.measured=ms<1320 || ms>=1440; raw.mode=raw.measured ? TM_OK : TM_LOST;
        if (raw.measured) raw.x+=.08;
        const double before=out.x;
        const char *source=phase_inertial_step(raw,1000,out);
        if (ms==1320) check(!strcmp(source,"imu_predict") && std::abs(out.x-before-.48)<.002,"240 ms camera gap");
        if (ms==1600) check(!strcmp(source,"optical") && std::abs(out.x-before-.08)<.001,"missing IMU fallback");
        if (ms==1760) check(!strcmp(source,"imu_init") && std::abs(out.x-before-.08)<.001,"resume without jump");
    }
}
