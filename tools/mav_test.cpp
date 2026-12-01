/**
 * @file mav_test.cpp
 * @brief Проверка связки «полётный контроллер → плата» по MAVLink (src/hw/mavlink_rx): раз в секунду печатает,
 *        что пришло — крен, тангаж, курс, высота, GPS, сколько пакетов и ошибок.
 *
 * Запуск на плате:  ./mav_test /dev/ttyS0 115200 [секунд] [журнал.csv]
 *   - «bytes» растут, а «msgs» нет → не та скорость порта (или перепутаны TX/RX — тогда и bytes 0);
 *   - «msgs» есть, «att» нет → контроллер не шлёт ATTITUDE (настроить поток телеметрии на этом UART);
 *   - «crc err» много → помехи или не та скорость.
 * Проверка на ПК: ./mav_test файл.bin — разобрать записанные/сгенерированные байты и напечатать итог.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <math.h>
#include <time.h>
#include <sys/stat.h>
#include <dirent.h>
#include "mavlink_rx.h"

/**
 * @brief Запущена ли на плате программа vo (ищем процесс с именем «vo» в /proc/<pid>/comm).
 *        Если да — порт контроллера у неё, второй читатель отнимал бы у неё байты.
 * @return 1 — запущена, 0 — нет
 */
static int vo_running(void)
{
    DIR *d = opendir("/proc");
    if (!d) return 0;
    int found = 0;
    struct dirent *e;
    while (!found && (e = readdir(d)) != NULL) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        char p[64], name[32] = "";
        snprintf(p, sizeof(p), "/proc/%s/comm", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(name, sizeof(name), f) && strcmp(name, "vo\n") == 0) found = 1;
        fclose(f);
    }
    closedir(d);
    return found;
}

static volatile sig_atomic_t running = 1;   ///< 0 — Ctrl+C

/**
 * @brief Ctrl+C: закончить.
 */
static void on_sig(int s) { (void)s; running = 0; }

/**
 * @brief Напечатать состояние одной строкой.
 * @param s состояние
 * @param t0 «сейчас» по тем же часам (для возраста данных); 0 — не печатать возраст
 */
static void print_state(const FcTelemetry &s)
{
    printf("bytes %llu msgs %u crc err %u att %u | roll %+6.1f pitch %+6.1f yaw %+6.1f deg | alt rel %.1f msl %.1f "
           "hud %.1f m | gs %.1f m/s | gps fix %d sats %d %.6f %.6f | sysid %d | sync %d RTT %.3f ms offset %.6f s\n",
           s.n_bytes, s.n_msgs, s.n_crc_err, s.n_att, s.roll * 180 / M_PI, s.pitch * 180 / M_PI, s.yaw * 180 / M_PI,
           s.alt_rel, s.alt_msl, s.hud_alt, s.groundspeed, s.fix, s.sats, s.lat, s.lon, s.sysid, s.sync_valid, s.sync_rtt*1000, s.sync_offset);
    fflush(stdout);
}

/**
 * @brief Точка входа: порт (или файл), скорость, сколько секунд слушать, куда писать журнал.
 */
int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: mav_test /dev/ttyS0 [baud 115200] [seconds 0=forever] [log.csv]\n"
                        "       mav_test file.bin   (parse bytes from a file)\n");
        return 1;
    }
    const char *dev = argv[1];
    struct stat st;
    if (stat(dev, &st) == 0 && S_ISREG(st.st_mode)) {
        // Файл: разобрать целиком без потока и напечатать итог.
        FILE *f = fopen(dev, "rb");
        if (!f) { perror(dev); return 1; }
        FILE *log = argc > 2 ? fopen(argv[2], "w") : NULL;
        mav_set_log(log);
        unsigned char b[4096];
        size_t n;
        while ((n = fread(b, 1, sizeof(b), f)) > 0) mav_feed(b, (int)n);
        fclose(f);
        FcTelemetry s;
        mav_get(&s);
        print_state(s);
        if (log) fclose(log);
        return 0;
    }
    int baud = argc > 2 ? atoi(argv[2]) : 115200;
    int secs = argc > 3 ? atoi(argv[3]) : 0;
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    if (vo_running()) {
        fprintf(stderr, "mav_test: vo is running and owns the port - its readings are in %s\n", MAV_LIVE_PATH);
        return 2;
    }
    mav_signs_from_cfg("/userdata/vo.cfg");     // знаки крена/тангажа — как у vo (показывать одинаково)
    if (mav_open(dev, baud) < 0) return 1;
    FILE *log = argc > 4 ? fopen(argv[4], "w") : NULL;
    mav_set_log(log);
    printf("mav_test: listening on %s at %d baud%s\n", dev, baud, log ? ", logging" : "");
    // Шаг 0,2 с: живые показания для веб — 5 раз в секунду, строка в терминал — раз в секунду.
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC,&ts);
    double begin=ts.tv_sec+ts.tv_nsec*1e-9, next=begin+.2;
    int i=0;
    while (running && !mav_poll(100)) {
        clock_gettime(CLOCK_MONOTONIC,&ts);
        double now=ts.tv_sec+ts.tv_nsec*1e-9;
        if (secs>0 && now-begin>secs+.1) break;
        if (now<next) continue;
        next+=.2;
        mav_write_live(MAV_LIVE_PATH, "mav_test");
        if (++i % 5 == 0) {
            FcTelemetry s;
            mav_get(&s);
            print_state(s);
            if (vo_running()) {     // запустилась vo (автозапуск записи) — уступаем ей порт
                printf("mav_test: vo started, giving the port to it\n");
                break;
            }
        }
    }
    unlink(MAV_LIVE_PATH);
    mav_close();
    if (log) fclose(log);
    return 0;
}
