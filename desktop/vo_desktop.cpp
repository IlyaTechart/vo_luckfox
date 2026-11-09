/**
 * @file vo_desktop.cpp
 * @brief vo_desktop — алгоритм vo на ПК: те же файлы src/vo (точки, KLT, RANSAC, путь), что и на
 *        плате, но кадры — из синтетического пролёта над снимком земли или из видеофайла.
 *
 * Зачем: на ПК можно остановить кадр, пройти по шагам, поменять параметры и сразу увидеть
 * результат; а на синтетике путь камеры известен точно — видно, на сколько ошибся алгоритм.
 * KLT здесь считает OpenCV (как `vo -cpu` на плате; результаты RVE совпадают до сотых пикселя).
 *
 * Запуск (из папки проекта, после ./desktop/build.sh):
 *   ./desktop/build/vo_desktop [ключи]              — все настройки из ОДНОГО файла desktop/vo_desktop.cfg
 *                                                     (снимок и все ключи со значениями; правьте его)
 *   ./desktop/build/vo_desktop другой.cfg [ключи]    — настройки из другого файла (ищется и в desktop/)
 *   ./desktop/build/vo_desktop снимок.jpg [ключи]     — всё в командной строке, без файла настроек
 *   ./desktop/build/vo_desktop запись.mp4             — кадры из видео (истины нет)
 * Ключи из командной строки добавляются после ключей файла (последнее значение побеждает).
 * Файл настроек — те же ключи, что в командной строке; # — комментарий до конца строки; путь с пробелами —
 * в кавычках. Переключатели (--gyro, --yaw-follow, --rve-guess, --fill-async, --auto-tune, --nogui, --nolog) можно писать со значением
 * 1 или 0. ОПИСАНИЕ ВСЕХ КЛЮЧЕЙ — в desktop/vo_desktop.cfg.
 * Логи: каждый запуск пишет в desktop/logs/ <дата_время>_<снимок>.txt (команда + итог) и .csv (все кадры).
 *
 * В конце печатается итог прогона (для пролёта — сравнение с истиной): длина пути, ошибка в конце,
 * наибольшая и средняя — в пикселях и в % от пройденного пути (главная цифра: < 1 % — хорошо),
 * ошибка при каждом возврате в начало, ошибка курса, худший кадр (самая большая ошибка движения
 * за один кадр), доля надёжных кадров и самая длинная потеря, число опорных кадров.
 *
 * Разбор дрейфа («где набежала ошибка»): итоговая ошибка пути — это сумма ошибок шагов (шаг алгоритма
 * за кадр минус истинный шаг). Ошибки шагов складываются по группам кадров: OK, OK со сменой опорного
 * кадра, PRED, LOST, LOST со сбросом опорного — видно, сколько ошибки (и ошибки курса) дала каждая
 * группа. Плюс 5 худших кадров и 5 худших опорных кадров с подробностями. В CSV (--csv) — всё по кадрам,
 * включая ошибку шага, подсказку, измеренное движение, rms, причину смены опорного, грубую оценку.
 * Клавиши в окне: пробел — пауза, n — шаг на кадр (на паузе), q / Esc — выход.
 */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <string>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include <ctype.h>
#include <stdlib.h>
#include <math.h>
#include <vector>
#include <algorithm>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#ifdef VO_BOARD
#include <unistd.h>
#include <pthread.h>
#include "rk_mpi_sys.h"
#include "rve_lk.h"
#include "h264enc.h"
#else
#include <opencv2/videoio.hpp>
#endif
#include "tracker.h"
#include "overlay.h"
#include "synth.h"
#include "remote.h"
#include "feature_grid.h"

#define DISP_W     1280     ///< ширина окна с кадром, пикселей
#define LOG_DIR    "logs"   ///< папка логов рядом с папкой сборки: desktop/logs
#define PLOT_SIZE  600      ///< размер окна с графиком пути, пикселей
#define TEXT_LINES 6        ///< строк текста над кадром

static FILE *summary_file = NULL;    ///< файл итога (.txt в desktop/logs) или NULL
static int   disp_w = DISP_W;        ///< ширина картинки с кадром (на плате для видео — меньше)
static int   plot_size = PLOT_SIZE;  ///< размер картинки с графиком пути
static int   remote_mode = 0;        ///< 1 — трекер на плате (--board): рисуем присланный снимок, а не свой

/**
 * @brief printf, который пишет и на экран, и в файл итога (если он открыт).
 */
static void say(const char *fmt, ...)
{
    va_list a;
    va_start(a, fmt);
    vprintf(fmt, a);
    va_end(a);
    if (summary_file) {
        va_start(a, fmt);
        vfprintf(summary_file, fmt, a);
        va_end(a);
    }
}

/**
 * @brief Папка desktop (на уровень выше desktop/build, где лежит сама программа), без «/» в конце.
 */
static std::string desktop_dir(void)
{
    char exe[1024];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);   // где лежит сама программа
    if (n <= 0) return ".";
    exe[n] = 0;
    std::string d(exe);
    d = d.substr(0, d.rfind('/'));                  // .../desktop/build (на плате — папка программы)
#ifdef VO_BOARD
    return d;                                       // на плате: настройки и логи — рядом с программой
#else
    return d.substr(0, d.rfind('/'));               // .../desktop
#endif
}

/**
 * @brief Прочитать файл настроек: ключи через пробелы и переводы строк, # — комментарий, "…" — одно слово.
 * @param path путь к файлу
 * @param[out] out слова-ключи по порядку
 * @return 0 — прочитан, -1 — не открылся
 */
static int read_config(const std::string &path, std::vector<std::string> &out)
{
    FILE *f = fopen(path.c_str(), "r");
    if (!f) return -1;
    std::string tok;
    int c, quoted = 0, comment = 0;
    while ((c = fgetc(f)) != EOF) {
        if (comment) { if (c == '\n') comment = 0; continue; }
        if (quoted) { if (c == '"') quoted = 0; else tok += (char)c; continue; }
        if (c == '#') { comment = 1; continue; }
        if (c == '"') { quoted = 1; continue; }
        if (isspace(c)) { if (!tok.empty()) { out.push_back(tok); tok.clear(); } continue; }
        tok += (char)c;
    }
    if (!tok.empty()) out.push_back(tok);
    fclose(f);
    return 0;
}

/**
 * @brief Найти файл настроек: как есть, иначе в папке desktop/ (и с добавкой .cfg).
 * @return путь или пустая строка
 */
static std::string find_config(const std::string &name)
{
    std::string dir = desktop_dir() + "/";
    const std::string cand[] = { name, name + ".cfg", dir + name, dir + name + ".cfg" };
    for (const std::string &c : cand)
        if (access(c.c_str(), R_OK) == 0) return c;
    return "";
}

/**
 * @brief Папка логов: desktop/logs; создаётся при надобности.
 * @param[out] dir путь к папке
 * @return 0 — есть, -1 — не получилось
 */
static int log_dir(std::string &dir)
{
    std::string d = desktop_dir() + "/" + LOG_DIR;
    mkdir(d.c_str(), 0755);
    struct stat sb;
    if (stat(d.c_str(), &sb) != 0 || !S_ISDIR(sb.st_mode)) return -1;
    dir = d;
    return 0;
}

/**
 * @brief Нарисовать кадр с пометками трекера и полосой текста (в цвете, для окна).
 * @param gray  кадр алгоритма
 * @param line0 первая строка текста (кадр, время, ошибка)
 * @return картинка BGR: полоса текста + кадр
 */
static cv::Mat draw_debug(const cv::Mat &gray, const char *line0)
{
    // Те же функции рисования, что и в отладочном видео платы: они рисуют в NV12 (Y + UV),
    // в конце NV12 переводится в BGR для окна.
    int dh = (disp_w * gray.rows / gray.cols) & ~1;
    Overlay ov;
    cv::resize(gray, ov.y, cv::Size(disp_w, dh), 0, 0, cv::INTER_NEAREST);
    ov.uv.create(dh / 2, disp_w / 2, CV_8UC2);
    ov.uv.setTo(cv::Scalar(128, 128));
    ov.scale = disp_w / (float)gray.cols;
    if (!remote_mode) tracker_snapshot();   // рисуем то, что трекер насчитал (с --board — снимок от платы)
    tracker_draw(ov);

    Overlay t;
    int th = (ov_line_height(disp_w) * TEXT_LINES + 5) & ~1;
    t.y.create(th, disp_w, CV_8UC1);
    t.y.setTo(cv::Scalar(16));
    t.uv.create(th / 2, disp_w / 2, CV_8UC2);
    t.uv.setTo(cv::Scalar(128, 128));
    t.scale = 1;
    ov_text(t, 0, line0, OV_GREEN);
    tracker_text(t, 1);

    cv::Mat a, b, out;
    cv::cvtColorTwoPlane(t.y, t.uv, a, cv::COLOR_YUV2BGR_NV12);
    cv::cvtColorTwoPlane(ov.y, ov.uv, b, cv::COLOR_YUV2BGR_NV12);
    cv::vconcat(a, b, out);
    return out;
}

/**
 * @brief Нарисовать путь: истина (зелёный) и оценка алгоритма (красный), вид сверху.
 * @param truth истинные положения (может быть пусто — видеофайл)
 * @param est   положения по алгоритму
 */
static cv::Mat draw_path(const std::vector<cv::Point2d> &truth, const std::vector<cv::Point2d> &est)
{
    cv::Mat img(plot_size, plot_size, CV_8UC3, cv::Scalar(30, 30, 30));
    // Масштаб — по самому дальнему отходу от начала (оба пути начинаются в 0).
    double r = 10;
    for (const auto &p : truth) r = std::max(r, std::max(fabs(p.x), fabs(p.y)));
    for (const auto &p : est) r = std::max(r, std::max(fabs(p.x), fabs(p.y)));
    double k = (plot_size / 2 - 20) / r;
    cv::Point2d c(plot_size / 2, plot_size / 2);
    auto to = [&](const cv::Point2d &p) { return cv::Point(cvRound(c.x + p.x * k), cvRound(c.y + p.y * k)); };
    for (size_t i = 1; i < truth.size(); i++) cv::line(img, to(truth[i - 1]), to(truth[i]), cv::Scalar(0, 200, 0), 1);
    for (size_t i = 1; i < est.size(); i++) cv::line(img, to(est[i - 1]), to(est[i]), cv::Scalar(0, 0, 255), 1);
    cv::circle(img, to(cv::Point2d(0, 0)), 4, cv::Scalar(255, 255, 255), 1);
    if (!truth.empty()) cv::circle(img, to(truth.back()), 4, cv::Scalar(0, 255, 0), -1);
    if (!est.empty()) cv::circle(img, to(est.back()), 4, cv::Scalar(0, 0, 255), -1);
    char s[96];
    snprintf(s, sizeof(s), "green: truth   red: vo   (half-size %.0f px)", r);
    cv::putText(img, s, cv::Point(8, 18), cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(220, 220, 220), 1);
    return img;
}

#ifdef VO_BOARD
// ---- Плата: картинка стенда (кадр + траектория) как видео H.264 в stdout (ключ --stream 1) ----
static FILE *stream_out = NULL;     ///< настоящий stdout — сюда идёт видео
static int   stream_stop = 0;       ///< 1 — поток видео должен выйти

/**
 * @brief Поток видео: сжимает готовые кадры аппаратным кодером и пишет в stdout (→ ssh → ffplay на ПК).
 */
static void *stream_thread(void *arg)
{
    (void)arg;
    while (!stream_stop && h264enc_run_once(stream_out) == 0) {}
    return NULL;
}

/**
 * @brief Отдать картинку (BGR) кодеру: BGR → YUV I420 → NV12 (U и V вперемешку) прямо в буфер кодера.
 * @param bgr картинка размера кодера
 */
static void stream_frame(const cv::Mat &bgr)
{
    cv::Mat y, uv, i420;
    int buf = h264enc_begin(y, uv);
    if (buf < 0) return;                    // кодер занят — кадр видео пропускаем
    cv::cvtColor(bgr, i420, cv::COLOR_BGR2YUV_I420);     // плоскости Y, U, V подряд
    int w = bgr.cols, h = bgr.rows;
    i420.rowRange(0, h).copyTo(y);
    cv::Mat u(h / 2, w / 2, CV_8UC1, i420.ptr(h)), v(h / 2, w / 2, CV_8UC1, i420.ptr(h) + (h / 2) * (w / 2));
    cv::Mat planes[2] = { u, v };
    cv::merge(planes, 2, uv);               // NV12: U, V парами
    h264enc_commit(buf);
}
#endif

#ifdef VO_BOARD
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
            "fill-async %d | RVE MinEigThr %d\n", fp->detect_w, fp->min_eig, fp->quality, fp->cell_quality,
            fp->edge_ratio, tp->rot_max_deg, tp->min_keep, tp->auto_tune, tp->fill_async, c.rve_min_eig);
    RveLk *lk = NULL, *lk_small = NULL;
    int n = 0, focal_set = 0;
    double ms_sum = 0, ms_max = 0;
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
        TrackerState st;
        std::vector<TrackerDrawPoint> pts;
        tracker_snapshot();
        tracker_get_snapshot(st, pts);
        if (remote_send_result(fd, st, (float)ms, pts) < 0) break;
    }
    fprintf(stderr, "vo_synth: %d frames, tracker %.1f ms avg, %.1f ms max\n", n, n ? ms_sum / n : 0, ms_max);
    close(fd);
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    RK_MPI_SYS_Exit();
    return 0;
}
#endif

/**
 * @brief Значение переключателя: «--ключ» или «--ключ 1» — включить, «--ключ 0» — выключить.
 * @param argv, argc ключи
 * @param[in,out] i номер ключа; если за ним идёт 0 или 1 — он «съедается»
 * @return 1 или 0
 */
static int onoff(char **argv, int argc, int &i)
{
    if (i + 1 < argc && (!strcmp(argv[i + 1], "0") || !strcmp(argv[i + 1], "1"))) {
        i++;
        return argv[i][0] == '1';
    }
    return 1;
}

/**
 * @brief Точка входа: разбор ключей → источник кадров → трекер → окна, CSV, итог.
 */
int main(int argc0, char **argv0)
{
    // Ключи: из файла настроек (*.cfg; по умолчанию — desktop/vo_desktop.cfg), потом из командной строки.
    std::vector<std::string> args(1, argv0[0]);
    // Нет ни файла настроек, ни снимка/видео в командной строке — берём desktop/vo_desktop.cfg.
    std::string cfg_name;
    int has_input = 0;
    for (int i = 1; i < argc0; i++) {
        std::string a = argv0[i];
        const char *e = strrchr(argv0[i], '.');
        if (a.size() > 4 && a.compare(a.size() - 4, 4, ".cfg") == 0) cfg_name = a;
        else if (a[0] != '-' && e && strchr("jJpPtTbBmMaAhH", e[1])) has_input = 1;   // .jpg .png .tif .bmp .mp4 .avi .h264…
    }
    for (int i = 1; i < argc0; i++)
        if (!strcmp(argv0[i], "--listen")) has_input = 1;  // плата ждёт кадры от ПК — снимок и файл настроек не нужны
    if (cfg_name.empty() && !has_input) cfg_name = "vo_desktop.cfg";
    if (!cfg_name.empty()) {
        std::string path = find_config(cfg_name);
        if (path.empty() || read_config(path, args) < 0) {
            fprintf(stderr, "vo_desktop: cannot read config %s (looked also in %s/)\n",
                    cfg_name.c_str(), desktop_dir().c_str());
            return 1;
        }
        printf("vo_desktop: config %s\n", path.c_str());
    }
    for (int i = 1; i < argc0; i++) {
        std::string a = argv0[i];
        if (!(a.size() > 4 && a.compare(a.size() - 4, 4, ".cfg") == 0)) args.push_back(a);
    }
    std::vector<char *> argvv;
    for (std::string &a : args) argvv.push_back(&a[0]);
    int argc = (int)argvv.size();
    char **argv = argvv.data();

    SynthParams sp;
    const char *input = NULL, *csv_path = NULL;
    double dur = -1, fps = 30;
    int gui = 1;
    int stream = 0;     // плата: 1 — картинка стенда видео H.264 в stdout (scripts/synth_view.sh)
    const char *board_host = NULL;  // ПК: трекер — на плате по этому адресу (кадры по сети, scripts/synth_usb.sh)
    int listen_port = 0;            // плата: ждать кадры от ПК на этом порту (vo_synth --listen 9000)
    int rve_mineig = 100;           // порог «цепкости» RVE (на ПК — передаётся плате при --board)
    int gyro = 0;       // 1 — трекер получает углы эмулированного гироскопа (включают ключи --gyro-…)
    int gyro_set = -1;  // --gyro 1 / 0 — явно включить или выключить (сильнее, чем --gyro-…); -1 — не задано
    int nolog = 0;      // 1 — не писать логи в desktop/logs
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(a, "-w")) { sp.w = atoi(v); i++; }
        else if (!strcmp(a, "-h")) { sp.h = atoi(v); i++; }
        else if (!strcmp(a, "--scale")) { sp.scale = (float)atof(v); i++; }
        else if (!strcmp(a, "--period")) { sp.period = atof(v); i++; }
        else if (!strcmp(a, "--rot")) { sp.rot_deg = atof(v); i++; }
        else if (!strcmp(a, "--size")) { sp.size = atof(v); i++; }
        else if (!strcmp(a, "--blur")) { sp.blur = atof(v); i++; }
        else if (!strcmp(a, "--blur-k")) { sp.blur_k = atoi(v); i++; }
#ifdef VO_BOARD
        else if (!strcmp(a, "--rve-mineig")) { rve_mineig = atoi(v); rve_lk_set_min_eig(rve_mineig); i++; }
#else
        else if (!strcmp(a, "--rve-mineig")) { rve_mineig = atoi(v); i++; }   // на ПК — только для платы (--board)
#endif
        else if (!strcmp(a, "--noise")) { sp.noise = atof(v); i++; }
        else if (!strcmp(a, "--shake")) { sp.shake = atof(v); i++; }
        else if (!strcmp(a, "--shake-rot")) { sp.shake_rot = atof(v); i++; }
        else if (!strcmp(a, "--shake-hz")) { sp.shake_hz = atof(v); i++; }
        else if (!strcmp(a, "--seed")) { sp.seed = atoi(v); i++; }
        else if (!strcmp(a, "--fov")) { sp.fov_deg = atof(v); i++; }
        else if (!strcmp(a, "--yaw-follow")) sp.yaw_follow = onoff(argv, argc, i);
        else if (!strcmp(a, "--bank")) { sp.bank = atof(v); i++; }
        else if (!strcmp(a, "--tilt")) { sp.tilt = atof(v); i++; }
        else if (!strcmp(a, "--tilt-hz")) { sp.tilt_hz = atof(v); i++; }
        else if (!strcmp(a, "--gyro")) gyro_set = onoff(argv, argc, i);
        else if (!strcmp(a, "--gyro-scale")) { sp.gyro_scale = atof(v); gyro = 1; i++; }
        else if (!strcmp(a, "--gyro-noise")) { sp.gyro_noise = atof(v); gyro = 1; i++; }
        else if (!strcmp(a, "--gyro-bias")) { sp.gyro_bias = atof(v); gyro = 1; i++; }
        else if (!strcmp(a, "--nolog")) nolog = onoff(argv, argc, i);
        else if (!strcmp(a, "--rot-max")) { tracker_params()->rot_max_deg = (float)atof(v); i++; }
        else if (!strcmp(a, "--min-keep")) { tracker_params()->min_keep = atoi(v); i++; }
        else if (!strcmp(a, "--shift-frac")) { tracker_params()->shift_frac = (float)atof(v); i++; }
        else if (!strcmp(a, "--rve-guess")) tracker_params()->shift_only_guess = onoff(argv, argc, i);
        else if (!strcmp(a, "--fill-async")) tracker_params()->fill_async = onoff(argv, argc, i);
        else if (!strcmp(a, "--auto-tune")) tracker_params()->auto_tune = onoff(argv, argc, i);
        else if (!strcmp(a, "--fdw")) { features_params()->detect_w = atoi(v); i++; }
        else if (!strcmp(a, "--fq")) { features_params()->quality = (float)atof(v); i++; }
        else if (!strcmp(a, "--fcq")) { features_params()->cell_quality = (float)atof(v); i++; }
        else if (!strcmp(a, "--feig")) { features_params()->min_eig = (float)atof(v); i++; }
        else if (!strcmp(a, "--fedge")) { features_params()->edge_ratio = (float)atof(v); i++; }
        else if (!strcmp(a, "--crop")) { sscanf(v, "%d,%d,%d,%d", &sp.crop[0], &sp.crop[1], &sp.crop[2], &sp.crop[3]); i++; }
        else if (!strcmp(a, "--dur")) { dur = atof(v); i++; }
        else if (!strcmp(a, "--fps")) { fps = atof(v); i++; }
        else if (!strcmp(a, "--csv")) { csv_path = v; i++; }
        else if (!strcmp(a, "--nogui")) gui = !onoff(argv, argc, i);
        else if (!strcmp(a, "--stream")) stream = onoff(argv, argc, i);
        else if (!strcmp(a, "--board")) { board_host = v; i++; }
        else if (!strcmp(a, "--listen")) { listen_port = atoi(v); i++; }
        else if (a[0] != '-') input = a;
        else { fprintf(stderr, "unknown option %s\n", a); return 1; }
    }
    if (gyro_set >= 0) gyro = gyro_set;
#ifdef VO_BOARD
    if (listen_port > 0) return board_serve(listen_port);
#else
    if (listen_port > 0) { fprintf(stderr, "--listen works only on the board (vo_synth)\n"); return 1; }
#endif
    if (!input) {
        fprintf(stderr, "usage: vo_desktop <map.jpg | video.mp4> [options] (see vo_desktop.cpp)\n");
        return 1;
    }
    sp.w &= ~1;
    sp.h &= ~1;     // чётные размеры — для рисования в NV12
#ifdef VO_BOARD
    if (stream) {
        // stdout занят видео: копию настоящего stdout оставляем для видео, а дескриптор 1 направляем в
        // stderr — все сообщения (и итог) идут в stderr. До этого места программа ничего не печатает.
        if (isatty(STDOUT_FILENO)) { fprintf(stderr, "--stream 1: stdout is a terminal, use scripts/synth_view.sh\n"); return 1; }
        stream_out = fdopen(dup(STDOUT_FILENO), "wb");
        dup2(STDERR_FILENO, STDOUT_FILENO);
    }
#endif

    // Логи: desktop/logs/<дата_время>_<снимок>.txt (команда + итог) и .csv (все кадры).
    std::string csv_auto;
    if (!nolog) {
        std::string dir;
        if (log_dir(dir) == 0) {
            char stamp[32];
            time_t now = time(NULL);
            strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", localtime(&now));
            std::string base = input;
            base = base.substr(base.rfind('/') + 1);
            base = base.substr(0, base.rfind('.'));
            std::string stem = dir + "/" + stamp + "_" + base;
            summary_file = fopen((stem + ".txt").c_str(), "w");
            if (!csv_path) { csv_auto = stem + ".csv"; csv_path = csv_auto.c_str(); }
            if (summary_file) {
                fprintf(summary_file, "command:");
                for (int i = 0; i < argc; i++) fprintf(summary_file, " %s", argv[i]);
                fprintf(summary_file, "\n\n");
            }
            printf("vo_desktop: logs -> %s.txt / .csv\n", stem.c_str());
        } else {
            fprintf(stderr, "vo_desktop: cannot create desktop/%s, no logs\n", LOG_DIR);
        }
    }

    // Источник кадров: видео (по расширению) или пролёт над снимком.
    const char *ext = strrchr(input, '.');
    int is_video = ext && (!strcasecmp(ext, ".mp4") || !strcasecmp(ext, ".avi") || !strcasecmp(ext, ".mkv") ||
                           !strcasecmp(ext, ".mov") || !strcasecmp(ext, ".h264"));
#ifdef VO_BOARD
    if (is_video) { fprintf(stderr, "vo_synth: video files are not supported on the board\n"); return 1; }
    gui = 0;                        // окон на плате нет
#endif
#ifndef VO_BOARD
    cv::VideoCapture cap;
    if (is_video) {
        if (!cap.open(input)) { fprintf(stderr, "cannot open video %s\n", input); return 1; }
        double f = cap.get(cv::CAP_PROP_FPS);
        if (f > 1 && f < 200) fps = f;
        say("vo_desktop: video %s, %.1f fps\n", input, fps);
    } else
#endif
    {
        sp.fps = fps;
        if (synth_open(input, sp) < 0) return 1;
        if (dur < 0) dur = 2 * sp.period;
        say("vo_desktop: synthetic flight over %s\n  camera %dx%d, scale %.2f; %s\n",
               input, sp.w, sp.h, sp.scale, synth_info());
    }

    FILE *csv = NULL;
    if (csv_path) {
        csv = fopen(csv_path, "w");
        if (!csv) { perror(csv_path); return 1; }
        fprintf(csv, "frame,t,true_x,true_y,true_psi_deg,vo_x,vo_y,vo_psi_deg,err_px,mode,points,tracked,inliers,refs,"
                     "true_roll_deg,true_pitch_deg,step_err_x,step_err_y,step_err_psi_deg,true_speed_px,cells,rms,"
                     "ref_age,ref_switch,coarse,guess_dx,guess_dy,guess_rot_deg,m_dx,m_dy,m_rot_deg,imu,feig,fdw\n");
    }

#ifdef VO_BOARD
    // Плата: KLT — аппаратный RVE, как в vo. Кадр пролёта процессор кладёт в ячейку RVE (вместо RGA с камеры).
    if (RK_MPI_SYS_Init() != RK_SUCCESS) { fprintf(stderr, "RK_MPI_SYS_Init failed\n"); return 1; }
    RveLk *lk = rve_lk_open(sp.w, sp.h);
    RveLk *lk_small = sp.w >= 960 ? rve_lk_open(sp.w / 6, sp.h / 6) : NULL;
    if (!lk || (sp.w >= 960 && !lk_small)) { fprintf(stderr, "rve_lk_open failed\n"); return 1; }
    tracker_use_rve(lk, lk_small);
    say("  KLT: RVE (board)\n");
    // Видео: картинка 960 px кадр + квадрат траектории справа; размеры кодера кратны 16.
    pthread_t th_stream;
    int enc_w = 0, enc_h = 0;
    if (stream) {
        disp_w = 960;
        int dh = (ov_line_height(disp_w) * TEXT_LINES + 5) / 2 * 2 + (disp_w * sp.h / sp.w) / 2 * 2;
        plot_size = dh;
        enc_w = (disp_w + plot_size + 15) & ~15;
        enc_h = (dh + 15) & ~15;
        if (h264enc_open(enc_w, enc_h, 4000) < 0) return 1;
        pthread_create(&th_stream, NULL, stream_thread, NULL);
    }
#else
    tracker_use_rve(NULL, NULL);    // KLT — OpenCV, без железа платы
#endif
    // --board: трекер — на плате; ПК только рисует кадры, шлёт их и принимает результат.
    int bfd = -1;
    TrackerState rst = TrackerState();          // результат платы на этом кадре
    std::vector<TrackerDrawPoint> rpts;         // её точки (для рисования)
    double rtt_sum = 0;                         // время «отправить кадр — получить ответ», мс (сумма)
    if (board_host) {
        bfd = remote_connect(board_host, REMOTE_PORT);
        if (bfd < 0) { fprintf(stderr, "cannot connect to the board %s:%d (is vo_synth --listen running?)\n", board_host, REMOTE_PORT); return 1; }
        remote_mode = 1;
        // Настройки трекера и поиска — плате: она считает с теми же, что заданы здесь.
        const FeatureParams *fp = features_params();
        const TrackerParams *tp = tracker_params();
        RemoteConfig c = { REMOTE_CONFIG_MAGIC, fp->detect_w, fp->quality, fp->cell_quality, fp->min_eig, fp->edge_ratio,
                           tp->rot_max_deg, tp->shift_frac, tp->min_keep, tp->shift_only_guess, tp->fill_async,
                           tp->auto_tune, rve_mineig };
        if (remote_send(bfd, &c, sizeof(c)) < 0) { fprintf(stderr, "board: cannot send settings\n"); return 1; }
        say("  KLT: RVE on the board %s (frames over the network), RVE MinEigThr %d\n", board_host, rve_mineig);
    }
    if (gyro && is_video) { fprintf(stderr, "--gyro works only with a synthetic flight\n"); gyro = 0; }
    if (gyro) {
        tracker_set_focal(synth_focal());
        say("  gyro: on, scale error +-%.2f %%, noise %.2f deg, yaw bias %.3f deg/s\n",
               sp.gyro_scale, sp.gyro_noise, sp.gyro_bias);
    }
    std::vector<cv::Point2d> truth_path, est_path;
    std::vector<double> loop_err;   // ошибка при каждом возврате в начальную точку
    std::vector<double> loop_len;   // длина пути к этому моменту
    double err_max = 0, err_sum2 = 0;   // наибольшая и сумма квадратов ошибки положения, px
    double path_len = 0;            // длина истинного пути, px
    double psi_err_max = 0, psi_err = 0;    // ошибка курса: наибольшая и последняя, градусы
    double jump_max = 0;            // худший кадр: ошибка движения за один кадр, px
    int    jump_frame = 0;
    int    lost_run = 0, lost_run_max = 0, lost_run_frame = 0;  // самая длинная серия LOST
    cv::Point2d prev_truth(0, 0), prev_est(0, 0);
    double prev_tpsi = 0, prev_epsi = 0;
    double last_epsi = 0;                   // ошибка курса за последний шаг, ° (для CSV)
    // Разбор дрейфа: ошибки шагов по группам кадров (их векторная сумма по всем группам = итоговая ошибка).
    enum { G_OK, G_SWITCH, G_PRED, G_LOST, G_RESET, G_N };
    static const char *grp_name[G_N] = { "OK", "OK + new reference", "PRED (prediction)", "LOST (path stands)",
                                         "LOST + reference reset" };
    cv::Point2d grp_err[G_N];               // сумма ошибок шагов (вектор), px
    double grp_abs[G_N] = { 0 }, grp_psi[G_N] = { 0 };  // сумма модулей ошибок шагов, px; сумма ошибок курса, °
    int    grp_n[G_N] = { 0 };
    // Худшие кадры и опорные кадры.
    struct Bad { double e; int frame; char info[200]; };
    std::vector<Bad> worst;                 // все кадры с заметной ошибкой шага (потом — 5 худших)
    struct RefSeg { int id, first, frames, min_pts; double sum_inl; cv::Point2d err; double psi; char why[16]; };
    std::vector<RefSeg> segs;
    int prev_refs = 0;
    int paused = 0, step = 0, n = 0;
    // Время трекера (без рисования кадра пролёта): всего, наибольшее и по частям, мс.
    double t_trk_sum = 0, t_trk_max = 0, t_klt_sum = 0, t_fill_sum = 0, t_bg_sum = 0, t_coarse_sum = 0;
    double t_render_sum = 0;        // время рисования кадров пролёта, мс (в итоге — среднее)
    cv::Mat gray, frame;
    static const char *mode_name[] = { "OK", "PRED", "LOST" };

    for (int i = 0;; i++) {
        double t = i / fps;
#ifndef VO_BOARD
        if (is_video) {
            if (!cap.read(frame)) break;
            if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
            else gray = frame;
        } else
#endif
        {
            if (t > dur + 1e-9) break;
            int64 tr0 = cv::getTickCount();
            synth_render(t, gray);
            t_render_sum += (cv::getTickCount() - tr0) * 1000.0 / cv::getTickFrequency();
        }

        cv::Mat in = gray;          // кадр для трекера
        int slot = -1;              // его ячейка RVE (-1 — ПК, KLT на OpenCV)
#ifdef VO_BOARD
        slot = tracker_next_slot();
        in = rve_lk_slot_mat(lk, slot);
        gray.copyTo(in);            // в ячейку RVE, где не лежит опорный кадр
        rve_lk_slot_written(lk, slot);
#endif
        ImuSample imu = {};
        if (gyro) {
            SynthImu g = synth_imu(t);
            imu = { 1, g.roll, g.pitch, g.yaw };
        }
        int64 tt0 = cv::getTickCount();
        double tt;                  // время трекера на кадр, мс
        if (bfd >= 0) {
            // Кадр на плату, ответ — состояние её трекера и точки.
            RemoteFrame h = { REMOTE_FRAME_MAGIC, in.cols, in.rows, 0, t, gyro ? (float)synth_focal() : 0.0f,
                              imu.valid, (float)imu.roll, (float)imu.pitch, (float)imu.yaw };
            cv::Mat g = in.isContinuous() ? in : in.clone();
            float ms_board = 0;
            if (remote_send(bfd, &h, sizeof(h)) < 0 || remote_send(bfd, g.data, g.total()) < 0 ||
                remote_recv_result(bfd, rst, ms_board, rpts) < 0) {
                fprintf(stderr, "board connection lost at frame %d\n", i);
                break;
            }
            rtt_sum += (cv::getTickCount() - tt0) * 1000.0 / cv::getTickFrequency();
            tracker_set_snapshot(rst, rpts);
            tt = ms_board;
        } else {
            if (imu.valid) tracker_update(in, slot, t, &imu);
            else tracker_update(in, slot, t);
            tt = (cv::getTickCount() - tt0) * 1000.0 / cv::getTickFrequency();
        }
        const TrackerState *tsn = bfd >= 0 ? &rst : tracker_state();
        t_trk_sum += tt;
        t_trk_max = std::max(t_trk_max, tt);
        t_klt_sum += tsn->ms_klt;
        t_fill_sum += tsn->ms_fill;
        t_bg_sum += tsn->ms_fill_bg;
        t_coarse_sum += tsn->ms_coarse;
        const TrackerState *ts = tsn;
        est_path.push_back(cv::Point2d(ts->X, ts->Y));

        double err = 0;
        SynthPose tp = {};
        if (!is_video) {
            tp = synth_truth(t);
            truth_path.push_back(cv::Point2d(tp.x, tp.y));
            err = hypot(ts->X - tp.x, ts->Y - tp.y);
            err_max = std::max(err_max, err);
            err_sum2 += err * err;
            path_len += hypot(tp.x - prev_truth.x, tp.y - prev_truth.y);
            // Ошибка движения за этот кадр: насколько шаг алгоритма отличается от истинного шага.
            // Большое значение — срыв на конкретном кадре (его номер запоминаем).
            cv::Point2d e_step((ts->X - prev_est.x) - (tp.x - prev_truth.x), (ts->Y - prev_est.y) - (tp.y - prev_truth.y));
            double jump = hypot(e_step.x, e_step.y);
            if (i > 0 && jump > jump_max) { jump_max = jump; jump_frame = i; }
            double speed = hypot(tp.x - prev_truth.x, tp.y - prev_truth.y);
            double e_psi = remainder((ts->psi - prev_epsi) - (tp.psi - prev_tpsi), 2 * M_PI) * 180 / M_PI;
            last_epsi = i > 0 ? e_psi : 0;
            prev_truth = cv::Point2d(tp.x, tp.y);
            prev_est = cv::Point2d(ts->X, ts->Y);
            prev_tpsi = tp.psi;
            prev_epsi = ts->psi;
            // В какую группу кадр: режим + сменился ли на нём опорный кадр.
            int switched = ts->refs != prev_refs;
            int g = ts->mode == TM_OK ? (switched ? G_SWITCH : G_OK) : ts->mode == TM_PRED ? G_PRED :
                    (switched ? G_RESET : G_LOST);
            if (i > 0) {
                grp_err[g] += e_step;
                grp_abs[g] += jump;
                grp_psi[g] += e_psi;
                grp_n[g]++;
                if (jump > 0.5 || fabs(e_psi) > 0.2) {
                    Bad b;
                    b.e = jump + fabs(e_psi) * 10;   // курс тоже важен: 0,1° ≈ 1 px
                    b.frame = i;
                    snprintf(b.info, sizeof(b.info), "step err %.2f px, psi %+.2f deg | %s, pts %d found %d inl %d cells %d rms %.2f, "
                             "true step %.1f px, roll %+.1f, ref age %d%s%s, coarse %s",
                             jump, e_psi, mode_name[ts->mode], ts->points, ts->tracked, ts->m.inliers, ts->cells, ts->m.rms,
                             speed, tp.roll * 180 / M_PI, ts->ref_age, switched ? " NEW REF: " : "",
                             switched && ts->ref_why ? ts->ref_why : "", ts->coarse == 1 ? "ok" : ts->coarse == 2 ? "fail" : "-");
                    worst.push_back(b);
                }
            }
            // Опорные кадры: что накопилось за время жизни каждого.
            if (switched || segs.empty()) {
                RefSeg r = {};
                r.id = ts->refs;
                r.first = i;
                r.min_pts = 1 << 30;
                snprintf(r.why, sizeof(r.why), "%s", ts->ref_why && i > 0 ? ts->ref_why : "start");
                segs.push_back(r);
            }
            RefSeg &cs = segs.back();
            cs.frames++;
            cs.min_pts = std::min(cs.min_pts, ts->points);
            cs.sum_inl += ts->m.inliers;
            if (i > 0) { cs.err += e_step; cs.psi += e_psi; }
            prev_refs = ts->refs;
            psi_err = fabs(remainder(ts->psi - tp.psi, 2 * M_PI)) * 180 / M_PI;
            psi_err_max = std::max(psi_err_max, psi_err);
            // Возврат в начальную точку — каждые period секунд.
            double k = t / sp.period;
            if (i > 0 && fabs(k - floor(k + 0.5)) * sp.period * fps < 0.5) {
                loop_err.push_back(err);
                loop_len.push_back(path_len);
            }
        }
        // Самая длинная серия кадров LOST (движение в это время теряется).
        lost_run = ts->mode == TM_LOST ? lost_run + 1 : 0;
        if (lost_run > lost_run_max) { lost_run_max = lost_run; lost_run_frame = i - lost_run + 1; }
        n++;
        if (csv) {
            const SynthPose &pp = tp;
            double sx = 0, sy = 0, spd = 0;
            if (!is_video && truth_path.size() >= 2 && est_path.size() >= 2) {
                size_t k2 = truth_path.size() - 1;
                sx = (est_path[k2].x - est_path[k2 - 1].x) - (truth_path[k2].x - truth_path[k2 - 1].x);
                sy = (est_path[k2].y - est_path[k2 - 1].y) - (truth_path[k2].y - truth_path[k2 - 1].y);
                spd = hypot(truth_path[k2].x - truth_path[k2 - 1].x, truth_path[k2].y - truth_path[k2 - 1].y);
            }
            fprintf(csv, "%d,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%d,%.3f,"
                         "%d,%s,%s,%.2f,%.2f,%.3f,%.2f,%.2f,%.3f,%d,%.3g,%d\n", i, t, pp.x, pp.y,
                    pp.psi * 180 / M_PI, ts->X, ts->Y, ts->psi * 180 / M_PI, err, mode_name[ts->mode],
                    ts->points, ts->tracked, ts->m.inliers, ts->refs, pp.roll * 180 / M_PI, pp.pitch * 180 / M_PI,
                    sx, sy, last_epsi, spd, ts->cells, ts->m.rms, ts->ref_age,
                    ts->ref_age == 0 && ts->ref_why ? ts->ref_why : "-",
                    ts->coarse == 1 ? "ok" : ts->coarse == 2 ? "fail" : "-",
                    ts->guess.dx, ts->guess.dy, ts->guess.theta * 180 / M_PI, ts->m.dx, ts->m.dy, ts->m.theta * 180 / M_PI, ts->imu,
                    ts->feig, ts->fdw);
            if (i % 10 == 0) fflush(csv);   // CSV читают на ходу (веб-интерфейс рисует путь) — не копить долго
        }

        if (gui || stream) {
            char line0[200];
            if (is_video)
                snprintf(line0, sizeof(line0), "frame %d  t %.2f s", i, t);
            else
                snprintf(line0, sizeof(line0), "frame %d  t %.2f s | truth X %+.1f Y %+.1f psi %+.2f roll %+.1f pitch %+.1f | err %.2f px (max %.1f)",
                         i, t, tp.x, tp.y, tp.psi * 180 / M_PI, tp.roll * 180 / M_PI, tp.pitch * 180 / M_PI, err, err_max);
#ifdef VO_BOARD
            cv::Mat canvas(enc_h, enc_w, CV_8UC3, cv::Scalar(20, 20, 20)), dbg = draw_debug(gray, line0);
            dbg.copyTo(canvas(cv::Rect(0, 0, dbg.cols, dbg.rows)));
            draw_path(truth_path, est_path).copyTo(canvas(cv::Rect(dbg.cols, 0, plot_size, plot_size)));
            stream_frame(canvas);
            continue;
#endif
            cv::imshow("vo_desktop", draw_debug(gray, line0));
            cv::imshow("path", draw_path(truth_path, est_path));
            // Пауза: ждём клавишу; иначе — короткое ожидание, чтобы окно успело обновиться.
            for (;;) {
                int key = cv::waitKey(paused && !step ? 50 : 1) & 0xff;
                if (key == 'q' || key == 27) { i = 1 << 30; break; }
                if (key == ' ') paused = !paused;
                if (key == 'n') { step = 1; break; }
                if (!paused || step) { step = 0; break; }
            }
            if (i >= (1 << 30)) break;
        }
    }

    // Итог прогона.
    if (bfd >= 0) {     // сказать плате, что кадров больше не будет
        RemoteFrame h = {};
        h.magic = REMOTE_FRAME_MAGIC;
        h.end = 1;
        remote_send(bfd, &h, sizeof(h));
        close(bfd);
    }
    const TrackerState *ts = bfd >= 0 ? &rst : tracker_state();
    say("\n==== summary ====\n");
    say("frames %d (%.1f s): OK %.1f %%, PRED %d, LOST %d (longest %d frames from frame %d), reference frames %d\n",
           n, n / fps, n > 1 ? 100.0 * ts->frames_ok / (n - 1) : 0, ts->frames_pred, ts->frames_lost,
           lost_run_max, lost_run_frame, ts->refs);
    if (n > 0)
        say("tracker time per frame: %.1f ms avg, %.1f ms max (klt %.1f, coarse %.1f, fill %.1f, fill in background %.1f); "
            "rendering the synthetic frame %.1f ms\n", t_trk_sum / n, t_trk_max, t_klt_sum / n, t_coarse_sum / n,
            t_fill_sum / n, t_bg_sum / n, t_render_sum / n);
    if (bfd >= 0 && n > 0)
        say("board round trip per frame (send frame + track + reply): %.1f ms avg -> %.1f frames/s\n",
            rtt_sum / n, 1000.0 * n / std::max(rtt_sum, 1.0));
    if (!is_video && n > 1) {
        double fin = hypot(est_path.back().x - truth_path.back().x, est_path.back().y - truth_path.back().y);
        double pct = path_len > 0 ? 100.0 / path_len : 0;
        say("path length %.0f px; reference frame every %.0f px\n", path_len, path_len / std::max(1, ts->refs));
        say("position error: final %.2f px = %.3f %% of path, max %.2f px, rms %.2f px\n",
               fin, fin * pct, err_max, sqrt(err_sum2 / n));
        say("error at return to start:");
        for (size_t j = 0; j < loop_err.size(); j++)
            say(" %.2f px (%.3f %%)", loop_err[j], loop_len[j] > 0 ? 100 * loop_err[j] / loop_len[j] : 0);
        say("%s\n", loop_err.empty() ? " none (run shorter than one period)" : "");
        say("heading error: final %.3f deg, max %.3f deg\n", psi_err, psi_err_max);
        say("worst frame: motion error %.2f px at frame %d (t %.2f s)\n", jump_max, jump_frame, jump_frame / fps);
        // Разбор дрейфа: где набежала ошибка.
        say("\n---- where the error came from (sum of per-frame step errors by frame group) ----\n");
        say("  %-24s %6s %14s %16s %14s\n", "group", "frames", "net error, px", "sum |step|, px", "heading, deg");
        cv::Point2d tot(0, 0);
        for (int g = 0; g < G_N; g++) {
            tot += grp_err[g];
            say("  %-24s %6d %14.1f %16.1f %+14.2f\n", grp_name[g], grp_n[g], hypot(grp_err[g].x, grp_err[g].y),
                   grp_abs[g], grp_psi[g]);
        }
        say("  (net errors add up as vectors: total %.1f px = final error)\n", hypot(tot.x, tot.y));
        say("  note: a heading error makes later OK frames look wrong too (path is drawn at a wrong angle)\n");
        // 5 худших опорных кадров (по ошибке, набежавшей за их жизнь).
        std::sort(segs.begin(), segs.end(), [](const RefSeg &a, const RefSeg &b) {
            return hypot(a.err.x, a.err.y) + fabs(a.psi) * 10 > hypot(b.err.x, b.err.y) + fabs(b.psi) * 10; });
        say("\n---- worst reference frames ----\n");
        for (size_t j = 0; j < segs.size() && j < 5; j++)
            say("  ref #%d (from frame %d, t %.2f s, made because: %s): %d frames, error %.1f px, heading %+.2f deg, "
                   "min points %d, mean inliers %.0f\n", segs[j].id, segs[j].first, segs[j].first / fps, segs[j].why,
                   segs[j].frames, hypot(segs[j].err.x, segs[j].err.y), segs[j].psi, segs[j].min_pts,
                   segs[j].sum_inl / std::max(1, segs[j].frames));
        // 5 худших кадров.
        std::sort(worst.begin(), worst.end(), [](const Bad &a, const Bad &b) { return a.e > b.e; });
        say("\n---- worst frames ----\n");
        for (size_t j = 0; j < worst.size() && j < 5; j++)
            say("  frame %d (t %.2f s): %s\n", worst[j].frame, worst[j].frame / fps, worst[j].info);
        say("\n");
        // Оценка по дрейфу в % от пути (как принято сравнивать одометрии).
        double drift = fin * pct;
        say("verdict: drift %.3f %% of path -> %s\n", drift,
               drift < 0.5 ? "very good (< 0.5 %)" : drift < 1 ? "good (< 1 %)" : drift < 3 ? "fair (1-3 %)" : "bad (> 3 %)");
    }
    if (csv) fclose(csv);
    if (summary_file) fclose(summary_file);
#ifdef VO_BOARD
    fflush(stdout);
    if (stream) {
        stream_stop = 1;
        h264enc_stop();
        pthread_join(th_stream, NULL);
        h264enc_close();
    }
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    RK_MPI_SYS_Exit();
#endif
    return 0;
}
