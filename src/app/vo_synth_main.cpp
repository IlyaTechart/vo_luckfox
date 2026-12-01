/**
 * @file vo_synth_main.cpp
 * @brief vo_synth — трекер vo на плате для синтетических проверок: кадры рисует ноутбук, плата считает.
 *
 * Зачем: на синтетике путь известен точно — видно ошибку алгоритма. Рисовать пролёт на плате медленно, поэтому
 * его рисует ПК-стенд (desktop/vo_desktop --board), а плата только считает тем же трекером (src/vo), что и `vo`,
 * с фазовой корреляцией. Настройки приходят
 * при подключении (из desktop/vo_desktop.cfg и ключей стенда). Протокол — desktop/remote.h.
 *
 * Запуск (на плате, обычно сам через ./scripts/synth_usb.sh или веб-интерфейс):
 *   /userdata/synth/vo_synth [--listen ПОРТ]     — ждать ноутбук (порт по умолчанию 9000), посчитать прогон, выйти
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <vector>
#include <cmath>
#include <string>
#include <algorithm>
#include <opencv2/core.hpp>
#include "tracker.h"
#include "remote.h"

/**
 * @brief Режим платы «--listen ПОРТ»: ждать ноутбук, принимать кадры в серый кадр, считать
 *        одометрию и отвечать результатом (desktop/remote.h). Кадры рисует ноутбук — быстро и без сжатия.
 * @param port TCP-порт
 * @return 0 — ноутбук закончил, 1 — ошибка
 */
static int board_serve(int port)
{
    fprintf(stderr, "vo_synth: waiting for the PC on port %d\n", port);
    int fd = remote_accept(port);
    if (fd < 0) return 1;
    // Сначала — настройки трекера и поиска от ПК.
    RemoteConfig c;
    float tilt_ms = 0;  // Пакет VOC2 описывает трекер без сглаживания.
    if (remote_recv(fd, &c.magic, sizeof(c.magic)) < 0 || (c.magic != REMOTE_CONFIG_MAGIC && c.magic != REMOTE_CONFIG_TILT_MAGIC) ||
        remote_recv(fd,(char*)&c+4,sizeof(c)-4)<0 ||
        (c.magic == REMOTE_CONFIG_TILT_MAGIC && remote_recv(fd,&tilt_ms,sizeof(tilt_ms))<0) ||
        !std::isfinite(tilt_ms) || tilt_ms<0) {
        fprintf(stderr, "vo_synth: no settings from the PC\n");
        close(fd);
        return 1;
    }
    TrackerParams *tp = tracker_params();
    tp->tilt_filter_ms=tilt_ms;
    tp->phase_width=c.phase_width;
    tp->phase_response=c.phase_response;
    tp->phase_overlap=c.phase_overlap;
    tp->phase_crop=c.phase_crop;
    tp->phase_psr=c.phase_psr;
    cv::Mat in;
    int n = 0, focal_set = 0;
    int status = 0;
    double ms_sum = 0, ms_max = 0;
    // «Как камера» (c.realtime): виртуальное время. Кадр k «снят» в момент t_k (из заголовка). Плата обрабатывает
    // кадры по одному: начало = max(съёмка, конец прошлого), длительность = измеренное время трекера + prep_ms
    // (подготовка кадра RGA в vo). Пока плата занята, кадры ждут в очереди (буферы драйвера камеры); если в очереди
    // уже cam_queue кадров — новый кадр пропускается, как у настоящей камеры. Ноутбук при этом шлёт кадры «в ногу» —
    // прогон повторяем, а время — как в настоящем полёте.
    std::vector<double> waiting;        // начала уже принятых кадров, которые ещё не начались к моменту нового кадра
    double busy_until = 0;              // когда плата освободится (виртуальное время), мс
    int dropped_n = 0;
    double lat_sum = 0, lat_max = 0, busy_sum = 0, t_first = -1, t_last = 0;
    for (;;) {
        RemoteFrame h;
        if (remote_recv(fd,&h.magic,sizeof(h.magic))<0 || h.magic!=REMOTE_FRAME_MAGIC ||
            remote_recv(fd,(char*)&h+4,sizeof(h)-4)<0) { status=1; break; }
        if (h.end) break;
        if (in.empty()) {
            if (h.w < 32 || h.h < 32 || h.w > 4096 || h.h > 4096) {
                fprintf(stderr, "vo_synth: unsupported frame size %dx%d\n", h.w, h.h);
                status=1; break;
            }
            in.create(h.h,h.w,CV_8UC1);
        }
        if (h.w != in.cols || h.h != in.rows) {
            fprintf(stderr, "vo_synth: expected frame %dx%d, got %dx%d\n", in.cols, in.rows, h.w, h.h);
            status = 1;
            break;
        }
        if (remote_recv(fd, in.data, in.total()) < 0) { status=1; break; }
        if (h.focal > 0 && !focal_set) { tracker_set_focal(h.focal); focal_set = 1; }
        double arrive = h.t * 1000.0;       // когда кадр «снят», мс
        if (t_first < 0) t_first = arrive;
        t_last = arrive;
        double start = arrive;
        if (c.realtime) {
            // Кто из принятых кадров к моменту съёмки этого ещё не начат — тот занимает буфер очереди.
            waiting.erase(std::remove_if(waiting.begin(), waiting.end(), [&](double s) { return s <= arrive; }),
                          waiting.end());
            if ((int)waiting.size() >= c.cam_queue) {       // очередь полна — кадр пропал
                dropped_n++;
                if (remote_send_result(fd, TrackerState(), 0, std::vector<TrackerDrawPoint>(), 1, 0) < 0) break;
                continue;
            }
            start = std::max(arrive, busy_until);
        }
        int64 t0 = cv::getTickCount();
        if (h.imu_valid) {
            ImuSample imu = { 1, h.roll, h.pitch, h.yaw };
            tracker_update(in, -1, h.t, &imu, h.height);
        } else {
            tracker_update(in, -1, h.t, NULL, h.height);
        }
        double ms = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
        ms_sum += ms;
        ms_max = std::max(ms_max, ms);
        n++;
        double latency = 0;                 // от съёмки до готового результата, мс
        if (c.realtime) {
            double dur = ms + c.prep_ms;
            busy_until = start + dur;
            busy_sum += dur;
            waiting.push_back(start);
            latency = busy_until - arrive;
            lat_sum += latency;
            lat_max = std::max(lat_max, latency);
        }
        TrackerState st;
        std::vector<TrackerDrawPoint> pts;
        tracker_snapshot();
        tracker_get_snapshot(st, pts);
        if (remote_send_result(fd, st, (float)ms, pts, 0, (float)latency) < 0) break;
    }
    fprintf(stderr, "vo_synth: %d frames, tracker %.1f ms avg, %.1f ms max\n", n, n ? ms_sum / n : 0, ms_max);
    if (c.realtime && n > 0) {
        double span = std::max(t_last - t_first, 1.0);
        fprintf(stderr, "vo_synth: like a camera: %d of %d frames dropped (%.1f %%), latency %.0f ms avg, %.0f ms max, "
                "board busy %.0f %% of the time\n", dropped_n, n + dropped_n, 100.0 * dropped_n / (n + dropped_n),
                lat_sum / n, lat_max, 100.0 * busy_sum / span);
    }
    close(fd);
    return status;
}

/**
 * @brief Точка входа: разобрать «--listen ПОРТ» и обслужить один прогон стенда.
 * @return 0 — прогон закончен, 1 — ошибка
 */
int main(int argc, char **argv)
{
    int port = REMOTE_PORT;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--listen") && i + 1 < argc) port = atoi(argv[++i]);
        else { fprintf(stderr, "usage: vo_synth [--listen PORT]   (frames come from desktop/vo_desktop --board)\n"); return 1; }
    }
    return board_serve(port);
}
