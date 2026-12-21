/** @file runtime_guard_test.cpp
 * @brief Проверки заголовков стенда, восстановления H.265 и остановки зависшей службы. Запуск через CTest. */
#include "remote.h"
#include "../src/ipc/child_stop.h"
#include "../src/hw/h265_packet.h"
#include <cstdio>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"Failed: %s\n",#x); return 1; } } while (0) ///< Проверка в Release.

/** @brief Проверить границы данных и завершение только собственного дочернего процесса. @return Код теста. */
int main()
{
    RemoteConfig c{};
    c.magic = REMOTE_CONFIG_MAGIC;
    c.algorithm = VO_PHASE;
    c.phase_width = 64;
    CHECK(remote_config_valid(c,0));
    c.phase_width = 0;
    CHECK(!remote_config_valid(c,0));
    c.phase_width = 128;
    c.phase_response = NAN;
    CHECK(!remote_config_valid(c,0));
    c.phase_response = .2f;
    c.realtime = 1;
    CHECK(!remote_config_valid(c,0));
    c.cam_queue = 4;
    CHECK(remote_config_valid(c,0) && !remote_config_valid(c,INFINITY));
    RemoteFrame h{};
    h.w = 1920;
    h.h = 1080;
    h.height = NAN;
    CHECK(remote_frame_valid(h,64));
    h.imu_valid = 1;
    h.yaw = NAN;
    CHECK(!remote_frame_valid(h,64));
    h.imu_valid = 0;
    h.w = 32;
    CHECK(!remote_frame_valid(h,512));

    const uint8_t key[] = {0,0,0,1,64,1,3,0,0,1,38,1};
    const uint8_t pred[] = {0,0,1,2,1};
    CHECK(h265_is_idr(key,sizeof(key)) && !h265_is_idr(key,sizeof(key)-1));
    CHECK(!h265_is_idr(pred,sizeof(pred)));

    int sync[2];
    CHECK(!pipe(sync));
    pid_t child = fork();
    CHECK(child >= 0);
    if (!child) {
        close(sync[0]);
        signal(SIGTERM,SIG_IGN);
        alarm(3);
        if (write(sync[1],"x",1)!=1) _exit(1);
        for (;;) pause();
    }
    close(sync[1]);
    char ready;
    CHECK(read(sync[0],&ready,1)==1);
    close(sync[0]);
    CHECK(child_stop(child,3)==1);
    CHECK(waitpid(child,nullptr,WNOHANG)<0 && errno==ECHILD);
    return 0;
}
