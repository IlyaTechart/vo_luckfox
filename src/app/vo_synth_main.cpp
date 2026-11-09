/**
 * @file vo_synth_main.cpp
 * @brief vo_synth — трекер vo на плате для синтетических проверок: кадры рисует ноутбук, плата считает.
 *
 * Зачем: на синтетике путь известен точно — видно ошибку алгоритма. Рисовать пролёт на плате медленно, поэтому
 * его рисует ПК-стенд (desktop/vo_desktop --board), а плата только считает тем же трекером (src/vo), что и `vo`,
 * с KLT на аппаратном RVE. Своих файлов настроек у программы нет: настройки трекера ноутбук присылает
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
#include <algorithm>
#include <opencv2/core.hpp>
#include "rk_mpi_sys.h"
#include "rve_lk.h"
#include "tracker.h"
#include "feature_grid.h"
#include "remote.h"

/**
 * @brief Режим платы «--listen ПОРТ»: ждать ноутбук, принимать кадры прямо в ячейку RVE, считать
 *        одометрию и отвечать результатом (desktop/remote.h). Кадры рисует ноутбук — быстро и без сжатия.
 * @param port TCP-порт
 * @return 0 — ноутбук закончил, 1 — ошибка
 */
static int board_serve(int port)
{
    if (RK_MPI_SYS_Init() != RK_SUCCESS) { fprintf(stderr, "RK_MPI_SYS_Init failed\n"); return 1; }
    fprintf(stderr, "vo_synth: waiting for the PC on port %d\n", port);
    int fd = remote_accept(port);
    if (fd < 0) { RK_MPI_SYS_Exit(); return 1; }
    // Сначала — настройки трекера и поиска от ПК.
    RemoteConfig c;
    if (remote_recv(fd, &c, sizeof(c)) < 0 || c.magic != REMOTE_CONFIG_MAGIC) {
        fprintf(stderr, "vo_synth: no settings from the PC\n");
        close(fd);
        RK_MPI_SYS_Exit();
        return 1;
    }
    FeatureParams *fp = features_params();
    TrackerParams *tp = tracker_params();
    fp->detect_w = c.detect_w; fp->quality = c.quality; fp->cell_quality = c.cell_quality;
    fp->min_eig = c.min_eig; fp->edge_ratio = c.edge_ratio;
    tp->rot_max_deg = c.rot_max_deg; tp->shift_frac = c.shift_frac; tp->min_keep = c.min_keep;
    tp->shift_only_guess = c.shift_only_guess; tp->fill_async = c.fill_async; tp->auto_tune = c.auto_tune;
    rve_lk_set_min_eig(c.rve_min_eig);      // до rve_lk_open (он берёт порог при открытии)
    fprintf(stderr, "vo_synth: settings: fdw %d feig %g fq %g fcq %g fedge %g | rot-max %g min-keep %d auto-tune %d "
            "fill-async %d | RVE MinEigThr %d | %s\n", fp->detect_w, fp->min_eig, fp->quality, fp->cell_quality,
            fp->edge_ratio, tp->rot_max_deg, tp->min_keep, tp->auto_tune, tp->fill_async, c.rve_min_eig,
            c.realtime ? cv::format("like a camera: queue %d, prep %.1f ms", c.cam_queue, c.prep_ms).c_str()
                       : "lockstep (every frame)");
    RveLk *lk = NULL, *lk_small = NULL;
    int n = 0, focal_set = 0;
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
        if (remote_recv(fd, &h, sizeof(h)) < 0 || h.magic != REMOTE_FRAME_MAGIC || h.end) break;
        if (!lk) {      // размер кадра узнаём из первого сообщения
            lk = rve_lk_open(h.w, h.h);
            lk_small = h.w >= 960 ? rve_lk_open(h.w / 6, h.h / 6) : NULL;
            if (!lk || (h.w >= 960 && !lk_small)) { fprintf(stderr, "rve_lk_open failed\n"); break; }
            tracker_use_rve(lk, lk_small);
            fprintf(stderr, "vo_synth: PC connected, frames %dx%d, KLT on RVE\n", h.w, h.h);
        }
        // Кадр — прямо в ячейку RVE (где не лежит опорный), без промежуточных копий.
        int slot = tracker_next_slot();
        cv::Mat in = rve_lk_slot_mat(lk, slot);
        if (remote_recv(fd, in.data, (size_t)h.w * h.h) < 0) break;
        rve_lk_slot_written(lk, slot);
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
            tracker_update(in, slot, h.t, &imu);
        } else {
            tracker_update(in, slot, h.t);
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
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    RK_MPI_SYS_Exit();
    return 0;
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
