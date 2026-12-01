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
 *   VO_DEBUG=1 ./vo_synth …                      — проверка воспроизводимости RVE (debug_frame)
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
#include "rk_mpi_sys.h"
#include "rve_lk.h"
#include "tracker.h"
#include "feature_grid.h"
#include "remote.h"
#include "rga_prep.h"

/**
 * @brief Контрольная сумма блока байт (FNV-1a, 32 бита): одинаковые данные — одинаковая сумма.
 */
static uint32_t fnv(const unsigned char *p, size_t n)
{
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u;
    return h;
}

/**
 * @brief Отладка воспроизводимости (VO_DEBUG=1): что видит RVE и одинаково ли он отвечает.
 *
 * Каждый кадр: контрольная сумма кадра в ячейке RVE (то, что принято от ПК). Кадр 1 (опорный — кадр 0 в
 * ячейке 1 − slot): 10 раз KLT на RVE по одним и тем же точкам (сетка), подсказки A и B по очереди — сумма
 * ответа и отличие от первого ответа той же подсказки; 5 раз уменьшение RGA ×1/6 — сумма копии. Разные
 * ответы при одинаковых данных — случайность в железе/памяти (так нашли ошибку кэша 09.11.2026).
 * @param lk, lk_small экземпляры RVE (полный кадр и копии ×1/6)
 * @param slot ячейка с только что принятым кадром
 * @param n    номер кадра (сколько уже обработано)
 */
static void debug_frame(RveLk *lk, RveLk *lk_small, int slot, int n)
{
    cv::Mat m = rve_lk_slot_mat(lk, slot);
    fprintf(stderr, "dbg frame %d slot %d sum %08x\n", n, slot, fnv(m.data, m.total()));
    if (n != 1) return;
    std::vector<cv::Point2f> pts;
    for (int y = 40; y < m.rows - 40; y += 40)
        for (int x = 40; x < m.cols - 40; x += 40) pts.push_back(cv::Point2f((float)x + 0.3f, (float)y + 0.6f));
    // Подсказки чередуются (A, B, A, B…): если ответ RVE читается раньше, чем он записан, в нём остаётся
    // часть прошлого (другого!) ответа — суммы одной и той же подсказки начнут различаться.
    std::vector<cv::Point2f> first[2];              // первый ответ для подсказки A и B — с ним сравниваем
    std::vector<unsigned char> first_st[2];
    for (int r = 0; r < 10; r++) {
        std::vector<cv::Point2f> q;
        std::vector<unsigned char> st;
        static int al = getenv("VO_DEBUG_ALIGN") != NULL;     // подсказки, кратные 16 (адрес окна выровнен)
        cv::Point g = al ? (r % 2 ? cv::Point(-16, 16) : cv::Point(0, 0)) : (r % 2 ? cv::Point(-8, 3) : cv::Point(-11, 0));
        rve_lk_track(lk, 1 - slot, slot, pts, g, q, st);
        int found = 0;
        for (size_t i = 0; i < st.size(); i++) found += st[i];
        fprintf(stderr, "dbg klt try %d (guess %c): found %d of %zu, result sum %08x\n", r, r % 2 ? 'B' : 'A', found,
                pts.size(), fnv((const unsigned char *)q.data(), q.size() * sizeof(cv::Point2f)));
        int ab = r % 2;
        if (first[ab].empty()) { first[ab] = q; first_st[ab] = st; continue; }
        // Сколько точек отличается от первого ответа той же подсказки, насколько, и где они в списке.
        int nd = 0, nst = 0;
        float dmax = 0;
        std::string where;
        for (size_t i = 0; i < q.size(); i++) {
            float d = (float)cv::norm(q[i] - first[ab][i]);
            if (st[i] != first_st[ab][i]) nst++;
            if (d > 1e-4f) {
                nd++;
                dmax = std::max(dmax, d);
                if (nd <= 6) where += cv::format(" #%zu(%.2f)", i, d);
            }
        }
        fprintf(stderr, "dbg   vs first %c: %d points differ (max %.3f px), %d status differ:%s\n",
                ab ? 'B' : 'A', nd, dmax, nst, where.c_str());
    }
    if (!lk_small) return;
    for (int r = 0; r < 5; r++) {
        rga_scale_gray(rve_lk_slot_fd(lk, slot), m.cols, m.rows, rve_lk_slot_fd(lk_small, 1), m.cols / 6, m.rows / 6);
        cv::Mat s = rve_lk_slot_mat(lk_small, 1);
        fprintf(stderr, "dbg rga try %d: small sum %08x\n", r, fnv(s.data, s.total()));
    }
}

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
    float tilt_ms = 0;  // Пакет VOC2 описывает трекер без сглаживания.
    if (remote_recv(fd, &c.magic, sizeof(c.magic)) < 0 || (c.magic != REMOTE_CONFIG_MAGIC && c.magic != REMOTE_CONFIG_TILT_MAGIC) ||
        remote_recv(fd,(char*)&c+4,sizeof(c)-4)<0 ||
        (c.magic == REMOTE_CONFIG_TILT_MAGIC && remote_recv(fd,&tilt_ms,sizeof(tilt_ms))<0) ||
        !std::isfinite(tilt_ms) || tilt_ms<0) {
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
    tp->tilt_filter_ms=tilt_ms;
    tp->algorithm=c.algorithm; tp->phase_width=c.phase_width; tp->heading_imu=c.heading_imu;
    tp->height_threshold=c.height_threshold; tp->phase_response=c.phase_response;
    tp->phase_overlap=c.phase_overlap; tp->phase_crop=c.phase_crop; tp->phase_psr=c.phase_psr;
    rve_lk_set_min_eig(c.rve_min_eig);      // до rve_lk_open (он берёт порог при открытии)
    fprintf(stderr, "vo_synth: settings: fdw %d feig %g fq %g fcq %g fedge %g | rot-max %g min-keep %d auto-tune %d "
            "fill-async %d | RVE MinEigThr %d | %s\n", fp->detect_w, fp->min_eig, fp->quality, fp->cell_quality,
            fp->edge_ratio, tp->rot_max_deg, tp->min_keep, tp->auto_tune, tp->fill_async, c.rve_min_eig,
            c.realtime ? cv::format("like a camera: queue %d, prep %.1f ms", c.cam_queue, c.prep_ms).c_str()
                       : "lockstep (every frame)");
    RveLk *lk = NULL, *lk_small = NULL;
    int n = 0, focal_set = 0;
    int status = 0;
    double ms_sum = 0, ms_max = 0;
    int dbg = getenv("VO_DEBUG") != NULL;  // отладка воспроизводимости (debug_frame)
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
            remote_recv(fd,(char*)&h+4,sizeof(h)-4)<0 || h.end) break;
        if (!lk) {      // размер кадра узнаём из первого сообщения
            // Ограничение размеров до расчётов и выделения памяти в драйвере RVE.
            if (h.w < 32 || h.h < 32 || h.w > 4096 || h.h > 4096) {
                fprintf(stderr, "vo_synth: unsupported frame size %dx%d\n", h.w, h.h);
                status = 1;
                break;
            }
            lk = rve_lk_open(h.w, h.h);
            lk_small = h.w >= 960 ? rve_lk_open(h.w / 6, h.h / 6) : NULL;
            if (!lk || (h.w >= 960 && !lk_small)) { fprintf(stderr, "rve_lk_open failed\n"); break; }
            tracker_use_rve(lk, lk_small);
            fprintf(stderr, "vo_synth: PC connected, frames %dx%d, KLT on RVE\n", h.w, h.h);
        }
        // Кадр — прямо в ячейку RVE (где не лежит опорный), без промежуточных копий.
        int slot = tracker_next_slot();
        cv::Mat in = rve_lk_slot_mat(lk, slot);
        if (h.w != in.cols || h.h != in.rows) {
            fprintf(stderr, "vo_synth: expected frame %dx%d, got %dx%d\n", in.cols, in.rows, h.w, h.h);
            status = 1;
            break;
        }
        if (remote_recv(fd, in.data, in.total()) < 0) break;
        rve_lk_slot_written(lk, slot);
        if (dbg) debug_frame(lk, lk_small, slot, n);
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
            tracker_update(in, slot, h.t, &imu, h.height);
        } else {
            tracker_update(in, slot, h.t, NULL, h.height);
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
    tracker_stop_fill();
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    RK_MPI_SYS_Exit();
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
