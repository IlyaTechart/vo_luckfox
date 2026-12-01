/** @file range_client_probe.c
 * @brief ПК-стенд приёмника vo: по запросу печатает число отсчётов и свежий масштаб.
 */
#define _POSIX_C_SOURCE 200809L
#include "../src/hw/m01.h"
#include <stdio.h>
#include <time.h>

/** @brief Запускает настоящий путь IPC. @param[in] argc Число аргументов.
 * @param[in] argv UART, адрес подписчика, журнал. @return Код завершения.
 */
int main(int argc, char **argv)
{
    if (argc != 4 || m01_start(argv[1],argv[2],argv[3],-1)) return 1;
    while (getchar() != EOF) {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC,&ts);
        double now = ts.tv_sec + ts.tv_nsec * 1e-9;
        M01History h;
        m01_frame_history(now,&h);
        printf("%zu %.3f\n",h.count,m01_recent_scale(&h,now));
        fflush(stdout);
    }
    m01_stop();
    return 0;
}
