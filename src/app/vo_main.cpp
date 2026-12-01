/**
 * @file vo_main.cpp
 * @brief vo — визуальная одометрия на Luckfox Pico Zero. Сейчас: KLT от опорного кадра по многим
 *        точкам + RANSAC, путь в пикселях; полное разрешение 1920×1080.
 *
 * Что делает программа на этом этапе:
 *  1. Захват: камера пишет кадры UYVY 1920×1080 в буферы памяти rockit (camera.cpp).
 *  2. Подготовка: из кадра берётся яркость Y — серый кадр 1920×1080 без уменьшения, это вход
 *     алгоритма (с ключом `-small` кадр уменьшается до 320×180). Делает это аппаратный блок RGA
 *     (rga_prep.cpp) и пишет кадр сразу в память RVE — в одну из двух «ячеек» (rve_lk.cpp),
 *     поэтому кадр нигде не копируется. С ключом `-cpu` всё делает процессор (OpenCV).
 *  3. Алгоритм (tracker.cpp): опорный кадр и точки на нём равномерно по кадру (сетка 10×5,
 *     feature_grid.cpp); KLT находит их в новом кадре (аппаратный RVE: опорный кадр в одной ячейке,
 *     новый — в другой);
 *     RANSAC находит общее движение картинки (поворот + сдвиг) и отбрасывает выбросы
 *     (motion.cpp); надёжное движение добавляется к пути камеры.
 *  4. С ключом `-s` — отладочное видео: тот же серый кадр, который получает алгоритм
 *     (1920×1080; при -small — увеличенный до 960×540), с цветными пометками (overlay.cpp),
 *     сжимается аппаратным кодером H.264 (h264enc.cpp) и пишется в stdout.
 *
 * Настройки: файл `vo.cfg` рядом с программой (в проекте — vo.cfg в корне, скрипты deploy/stream
 * копируют его в /userdata/vo.cfg), потом ключи командной строки — они побеждают.
 *
 * Запуск:
 *  - на плате: `./vo` — только статистика раз в секунду; `./vo -cpu` — всё на процессоре;
 *    `./vo -small` — обработка в уменьшенном кадре 320×180; `-fq 0.02 -fcq 0.1 -feig 0.0001 -fdw 320` —
 *    пороги поиска точек (feature_grid), `-rotmax 1.5` — поворот для смены опорного кадра; `./vo -color` — не включать на камере
 *    чёрно-белый режим (по умолчанию включается: цвет не нужен, а сенсору без ИК-фильтра больше света);
 *  - с ПК:     `./scripts/stream.sh` — то же плюс окно ffplay с отладочным видео
 *    (внутри: `ssh luckfox /userdata/vo -s | ffplay ...`).
 *
 * С ключом `-s` в stdout идёт только видео, а все сообщения программы — в stderr.
 * Остановка: Ctrl+C (или закрыть окно ffplay).
 *
 * Запись полёта: `./vo -rec ПАПКА` (без -s, -small, -cpu) — в папку пишутся
 *  - `video.h264` — СЫРОЕ видео камеры (серый кадр алгоритма 1920×1080 без пометок, H.264 аппаратным кодером,
 *    -rec-kbps, по умолчанию 4000 кбит/с): потом его можно сколько угодно раз прогонять на стенде (vo_desktop);
 *  - `frames.csv` — по строке на кадр: время кадра, режим, путь, точки, шум, попал ли кадр в видео;
 *  - `points.bin` — снимок трекера на каждый кадр (точки, состояние, метры, контроллер; snaplog.h): по нему
 *    ПК (`flight_render`) собирает отладочное видео «как в вебе» из сырого видео;
 *  - `track.csv` — **трекер в метрах**, 10 строк/с: смещение от точки включения по X (вправо по кадру) и Y
 *    (к верхнему краю кадра), пройденный путь, высота. Метры = приращение пути vo в пикселях × H / f, где
 *    H — подтверждённая дальность M01 вдоль оси камеры, f — фокусное в пикселях из угла обзора -cam-hfov.
 * Оба файла раз в секунду принудительно сбрасываются на диск (fsync): при выключении питания теряется не
 * больше ~1 с. «Голый» H.264 (не MP4) не портится от обрыва. Запускает обычно scripts/board/flight_run.sh.
 *
 * Полётный контроллер: `-mav /dev/ttyS0 -mav-baud 115200` — приём MAVLink (mavlink_rx.cpp): крен, тангаж, курс,
 * высота, GPS. При записи полёта — `mav.csv` (все сообщения) и углы/высота в каждой строке frames.csv. Пока только
 * записываются (трекеру не передаются). Порт не открылся — vo работает дальше без контроллера.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <string>
#include <vector>
#include <deque>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "rk_mpi_sys.h"
#include "camera.h"
#include "h264enc.h"
#include "overlay.h"
#include "tracker.h"
#include "snaplog.h"
#ifdef VO_USE_CCORR
#include "ccorr_trace.h"
#endif
#include "rga_prep.h"
#include "rve_lk.h"
#include "feature_grid.h"
#include "mavlink_rx.h"
#include "m01.h"
#include "laser_spot.h"

#define SMALL_W  320    ///< ширина кадра алгоритма с ключом -small (1920 / 6)
#define SMALL_H  180    ///< высота кадра алгоритма с ключом -small (1080 / 6)
#define DBG_W    960    ///< ширина отладочного видео (кадр алгоритма уменьшается RGA; при -small — увеличивается)
#define DBG_H    540    ///< высота отладочного видео
#define TEXT_LINES 6    ///< строк текста на отладочном видео
#define TEXT_EVERY 6    ///< перерисовывать текст раз в столько кадров (5 раз в секунду)

static volatile int running = 1;    ///< 1 — работаем, 0 — пора выходить
static FILE        *stream_out = NULL;  ///< настоящий stdout — сюда идёт видео (ключ -s)
static int          dbg_kbps = 8000;    ///< битрейт отладочного видео, кбит/с (ключ -dbg-kbps)
static std::string  rec_dir;            ///< папка записи полёта (ключ -rec), пусто — не писать
static int          rec_kbps = 4000;    ///< битрейт записи полёта, кбит/с (ключ -rec-kbps)
static int          rec_points = 1;     ///< 1 — писать points.bin (снимки трекера для отладочного видео; ключ -rec-points)
static FILE *rec_index=NULL; ///< подтверждённый индекс видео
static FILE        *rec_csv = NULL;     ///< покадровый журнал полёта (frames.csv)
static int          rec_uv_ready[2] = { 0, 0 };  ///< 1 — в буфере кодера цвет уже нейтральный (UV = 128)
static std::string  mav_dev;            ///< порт полётного контроллера (ключ -mav), пусто — без контроллера
static int          mav_baud = 115200;  ///< его скорость, бод (ключ -mav-baud)
static int          mav_tilt = 0;       ///< 1 — учитывать крен/тангаж (после проверки осей камеры).
static int          mav_yaw = 0;        ///< 1 — курс контроллера в трекер как гироскоп: подсказка KLT, курс при LOST (ключ -mav-yaw)
static int          mav_yaw_sign = 1;   ///< знак курса контроллера относительно курса vo (ключ -mav-yaw-sign, ±1)
static int          mav_heading = 0;    ///< 1 — и курс ВСЕГО пути от контроллера (ключ -mav-heading; нужен -mav-yaw 1)
static int          mav_roll_sign = 1;  ///< знак крена контроллера (ключ -mav-roll-sign, ±1): +1 — крен вправо положителен
static int          mav_pitch_sign = 1; ///< знак тангажа контроллера (ключ -mav-pitch-sign, ±1): +1 — нос вверх положителен

static float        cam_hfov = 90.0f;   ///< угол обзора объектива по ширине кадра, градусы (ключ -cam-hfov) — для метров
static float        track_h0 = 0.3f;    ///< высота камеры над землёй на стоянке, м (ключ -track-h0): + к высоте контроллера
static float        track_alt = 100.0f; ///< высота только без настроенного контроллера, м (ключ -track-alt)
static FILE        *track_csv = NULL;   ///< трекер в метрах (track.csv в папке полёта)

static double now_sec(void);            // время, с (определена ниже)

/// Трекер в метрах: что накоплено к текущему кадру.
static struct {
    int    have;        ///< 1 — прошлый кадр уже был (есть от чего считать приращение)
    double px, py;      ///< путь vo на прошлом кадре, пиксели
    double x, y;        ///< смещение от точки старта, м (X — вправо по кадру, Y — к верхнему краю кадра)
    double dist;        ///< пройденный путь, м
    double h;           ///< высота, по которой считался последний кадр, м
    const char *src;    ///< источник масштаба: jc02 либо missing
} tk = { 0, 0, 0, 0, 0, 0, 0, "missing" };

/**
 * @brief Трекер в метрах: приращение пути vo за кадр (пиксели) × масштаб H / f → смещение от точки старта.
 *
 * Масштаб подтверждается для интервала между кадрами: самолёт набирает высоту — тот же сдвиг картинки
 * означает больше метров. Поэтому копим приращения, а не умножаем весь путь на одну высоту.
 * Наклоны (крен, тангаж) пока не учитываются — считаем, что камера смотрит прямо вниз, а земля ровная.
 * @param tr      состояние трекера после кадра (путь X, Y в пикселях, режим)
 * @param t       время кадра, с
 * @param frame   номер кадра (в файл — каждый 3-й, ~10 строк/с)
 * @param out_w   ширина кадра алгоритма, пикселей (для фокусного)
 * @param laser снимок ответов M01 до момента кадра, по монотонным часам камеры
 */
static void track_update(const TrackerState *tr, double t, int frame, int out_w, const M01History &laser)
{
    // Фокусное в пикселях: половина ширины кадра / tg(половины угла обзора).
    double f = out_w / 2.0 / tan(cam_hfov * M_PI / 360.0);
    struct PixelStep {
        double begin, end; ///< Время двух кадров, с.
        double dx, dy;     ///< Смещение в осях стартового кадра, пиксели.
    };
    static std::deque<PixelStep> pending;
    static double previous_time;
    if (!(t > previous_time)) {
        pending.clear();
        tk.have = 0;
    }
    if (tk.have && tr->mode != TM_LOST && !tr->initialized && !tr->no_height)
        pending.push_back({previous_time, t, tr->X - tk.px, tk.py - tr->Y});
    previous_time = t;
    tk.have = tr->mode != TM_LOST && !tr->no_height;
    tk.px = tr->X;
    tk.py = tr->Y;

    tk.h = m01_recent_scale(&laser, t);
    tk.src = std::isfinite(tk.h) ? "jc02" : "missing";
    while (!pending.empty()) {
        const PixelStep &step = pending.front();
        bool covered = laser.count && laser.samples[laser.count - 1].t >= step.end;
        if (!covered && t - step.begin <= M01_MAX_GAP_S) break;
        double scale = m01_interval_scale(&laser, step.begin, step.end) / f;
        if (std::isfinite(scale)) {
            tk.x += step.dx * scale;
            tk.y += step.dy * scale;
            tk.dist += std::hypot(step.dx, step.dy) * scale;
        }
        pending.pop_front();
    }
    if (track_csv && frame % 3 == 0) {
        static const char *mn[] = { "OK", "PRED", "LOST" };
        fprintf(track_csv, "%.3f,%s,%.2f,%.2f,%.1f,%.2f,%s\n", t, mn[tr->mode], tk.x, tk.y, tk.dist, tk.h, tk.src);
    }
}

/**
 * @brief Курс контроллера без скачков через ±180°: копим приращения, каждое приводим к (−π, π].
 * @param yaw курс из ATTITUDE, рад (−π…π)
 * @return непрерывный курс, рад
 */
static double unwrap_yaw(double yaw)
{
    static int have = 0;
    static double last = 0, acc = 0;
    if (!have) { have = 1; last = yaw; acc = yaw; return acc; }
    double d = yaw - last;
    while (d > M_PI) d -= 2 * M_PI;
    while (d <= -M_PI) d += 2 * M_PI;
    last = yaw;
    acc += d;
    return acc;
}

/**
 * @brief Обработчик SIGINT (Ctrl+C), SIGTERM и SIGPIPE (ПК закрыл соединение).
 *
 * Не завершает программу сразу, а просит главный цикл остановиться.
 * @param sig номер сигнала (не используется)
 */
static void on_signal(int sig)
{
    (void)sig;
    running = 0;
}

/**
 * @brief Текущее время в секундах (монотонные часы — для замера fps и длительностей).
 * @return время в секундах от произвольной точки отсчёта
 */
static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/**
 * @brief Поток отладочного видео: сжимает готовые кадры и пишет их в stdout.
 *
 * Сжатие и запись в ssh идут отдельно от главного цикла: сеть может притормозить,
 * а главный цикл ждать не должен (он только отдаёт кадры через h264enc_commit).
 * @param arg не используется (так требует pthread_create)
 * @return всегда NULL
 */
static void *stream_thread(void *arg)
{
    (void)arg;
    double t_sync = now_sec();
    while (true) {
        int r = h264enc_run_once(stream_out);
        if (r == 1) break;              // h264enc_stop(): программа завершается
        if (r < 0) {
            fprintf(stderr, "stream: write failed, stopping\n");
            running = 0;
            break;
        }
        // Запись полёта: раз в секунду — на диск (fsync), чтобы при выключении питания терять ≤ 1 с.
        if (!rec_dir.empty() && now_sec() - t_sync >= 1.0) {
            fsync(fileno(stream_out));
            if (rec_index) fsync(fileno(rec_index));
            t_sync = now_sec();
        }
    }
    return NULL;
}

/**
 * @brief Полоса текста для отладочного видео: рисуется заранее, раз в TEXT_EVERY кадров.
 *
 * putText в opencv-mobile медленный (свой встроенный шрифт), а цифры всё равно не успеваешь
 * читать 30 раз в секунду. Поэтому текст рисуется в отдельную полосу 5 раз в секунду, а в
 * каждый кадр полоса только копируется (это быстро).
 */
static cv::Mat text_y, text_uv;     ///< полоса текста: плоскости Y и UV

/**
 * @brief Перерисовать полосу текста.
 * @param w     ширина отладочного кадра
 * @param frame номер кадра
 * @param fps   последний измеренный fps
 * @param ms    последние времена: подготовка и весь алгоритм, мс
 */
static void render_text(int w, int frame, double fps, const double ms[2])
{
    Overlay t;
    int step = ov_line_height(w);                       // высота строки — как в ov_text
    int h = (step * TEXT_LINES + 4 + 1) & ~1;           // чётная: у UV высота вдвое меньше
    text_y.create(h, w, CV_8UC1);
    text_uv.create(h / 2, w / 2, CV_8UC2);
    text_y.setTo(cv::Scalar(16));                       // тёмный фон полосы
    text_uv.setTo(cv::Scalar(128, 128));
    t.y = text_y;
    t.uv = text_uv;
    t.scale = 1;

    char text[96];
    snprintf(text, sizeof(text), "frame %d  %.1f fps  prep %.1f ms  vo %.1f ms", frame, fps, ms[0], ms[1]);
    ov_text(t, 0, text, OV_GREEN);
    tracker_text(t, 1);
}

// ---- Отладочное видео: рисование в отдельном потоке ----
// Главный поток только кладёт кадр в буфер кодера (уменьшает его RGA — процессор при этом спит)
// и запоминает, что рисовать (tracker_snapshot). Пометки и текст рисует поток рисования, пока
// главный поток уже считает следующий кадр (и в основном ждёт RVE). Сжимает кадр третий поток —
// поток видео (stream_thread).
static pthread_mutex_t dbg_mtx = PTHREAD_MUTEX_INITIALIZER; ///< защищает задание рисования
static pthread_cond_t  dbg_cv  = PTHREAD_COND_INITIALIZER;  ///< «будильник» потока рисования
static int     dbg_buf = -1;        ///< буфер кодера, который ждёт рисования (-1 — нет задания)
static int     dbg_busy = 0;        ///< 1 — поток рисования занят (новый кадр видео пропускаем)
static cv::Mat dbg_y, dbg_uv;       ///< плоскости этого буфера
static int     dbg_by_rga = 0;      ///< 1 — яркость в буфер положил RGA (нужно сбросить кэш)
static float   dbg_scale = 1;       ///< во сколько раз видео больше кадра алгоритма
static int     dbg_frame = 0;       ///< номер кадра (для текста)
static double  dbg_fps = 0;         ///< fps (для текста)
static double  dbg_ms[2] = { 0, 0 };///< времена подготовки и алгоритма (для текста)

/**
 * @brief Поток рисования: ждёт буфер с кадром, рисует пометки и текст, отдаёт буфер кодеру.
 */
static void *draw_thread(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&dbg_mtx);
    while (running) {
        if (dbg_buf < 0) {
            pthread_cond_wait(&dbg_cv, &dbg_mtx);
            continue;
        }
        int buf = dbg_buf, frame = dbg_frame, by_rga = dbg_by_rga;
        double fps = dbg_fps, ms[2] = { dbg_ms[0], dbg_ms[1] };
        Overlay ov;
        ov.y = dbg_y;
        ov.uv = dbg_uv;
        ov.scale = dbg_scale;
        dbg_buf = -1;
        dbg_busy = 1;
        pthread_mutex_unlock(&dbg_mtx);

        // Яркость записал RGA мимо кэша — выбрасываем из кэша старые строки этого буфера.
        if (by_rga) h264enc_buf_for_cpu(buf);
        ov.uv.setTo(cv::Scalar(128, 128));      // цвета нет — серая картинка
        tracker_draw(ov);
        // Полоса текста сверху: перерисовываем раз в TEXT_EVERY кадров, копируем каждый кадр.
        if (text_y.empty() || frame % TEXT_EVERY == 0)
            render_text(ov.y.cols, frame, fps, ms);
        text_y.copyTo(ov.y.rowRange(0, text_y.rows));
        text_uv.copyTo(ov.uv.rowRange(0, text_uv.rows));
        h264enc_commit(buf);

        pthread_mutex_lock(&dbg_mtx);
        dbg_busy = 0;
    }
    pthread_mutex_unlock(&dbg_mtx);
    return NULL;
}

/**
 * @brief Отдать кадр в отладочное видео (из главного потока; не ждёт рисования и сжатия).
 *
 * Если поток рисования ещё занят прошлым кадром или у кодера нет свободного буфера, кадр видео
 * пропускается — обработка от этого не тормозит.
 * @param gray    кадр алгоритма
 * @param gray_fd его dma-buf (ячейка RVE) или -1 (режим -cpu: уменьшает процессор)
 * @param frame   номер кадра
 * @param fps     последний измеренный fps
 * @param ms      последние времена: подготовка и весь алгоритм, мс
 */
static void send_debug_frame(const cv::Mat &gray, int gray_fd, int frame, double fps, const double ms[2])
{
    pthread_mutex_lock(&dbg_mtx);
    int busy = dbg_busy || dbg_buf >= 0;
    pthread_mutex_unlock(&dbg_mtx);
    if (busy) return;

    cv::Mat y, uv;
    int buf = h264enc_begin(y, uv);
    if (buf < 0) return;
    // Кадр алгоритма → яркость видео 960×540: RGA прямо из ячейки RVE в буфер кодера.
    int by_rga = gray_fd >= 0 &&
                 rga_scale_gray(gray_fd, gray.cols, gray.rows, h264enc_buf_fd(buf), y.cols, y.rows) == 0;
    if (!by_rga)
        cv::resize(gray, y, y.size(), 0, 0, gray.cols > y.cols ? cv::INTER_AREA : cv::INTER_NEAREST);
    tracker_snapshot();         // что рисовать — на момент этого кадра

    pthread_mutex_lock(&dbg_mtx);
    dbg_buf = buf;
    dbg_y = y;
    dbg_uv = uv;
    dbg_by_rga = by_rga;
    dbg_scale = y.cols / (float)gray.cols;
    dbg_frame = frame;
    dbg_fps = fps;
    dbg_ms[0] = ms[0];
    dbg_ms[1] = ms[1];
    pthread_cond_signal(&dbg_cv);
    pthread_mutex_unlock(&dbg_mtx);
}

/**
 * @brief Запись полёта: отдать кодеру сырой кадр алгоритма (без пометок) — RGA копирует яркость прямо из
 *        ячейки RVE в буфер кодера, процессор кадр не трогает.
 * @param gray_fd dma-buf ячейки RVE с кадром
 * @param w, h    размер кадра
 * @param frame_id номер VO @param capture_t время захвата камеры
 * @return 1 — кадр передан кодеру, 0 — пропущен; подтверждение — video_index.csv
 */
static int record_frame(int gray_fd, int w, int h, int frame_id, double capture_t)
{
    cv::Mat y, uv;
    int buf = h264enc_begin(y, uv);
    if (buf < 0) return 0;
    if (!rec_uv_ready[buf & 1]) {       // цвет не нужен: один раз на буфер — нейтральный серый
        uv.setTo(cv::Scalar(128, 128));
        rec_uv_ready[buf & 1] = 1;
    }
    if (rga_scale_gray(gray_fd, w, h, h264enc_buf_fd(buf), y.cols, y.rows) < 0) {
        h264enc_cancel(buf);            // ошибка подготовки не должна записывать старую картинку
        return 0;
    }
    h264enc_commit(buf,frame_id,(uint64_t)llround(capture_t*1e9));
    return 1;
}

/**
 * @brief Это имя файла настроек (оканчивается на .cfg)?
 * @param a слово из командной строки
 * @return 1 — да, 0 — нет
 */
static int is_cfg(const char *a)
{
    size_t n = strlen(a);
    return n > 4 && strcmp(a + n - 4, ".cfg") == 0;
}

/**
 * @brief Файл настроек по умолчанию: vo.cfg в той же папке, что и сама программа.
 *
 * Путь к программе берём из /proc/self/exe — так файл найдётся, из какой бы папки ни запускали.
 * @return путь к файлу (на плате обычно /userdata/vo.cfg)
 */
static std::string default_config(void)
{
    char exe[512];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (n <= 0) return "vo.cfg";
    exe[n] = 0;
    std::string d(exe);
    return d.substr(0, d.rfind('/') + 1) + "vo.cfg";
}

/**
 * @brief Какой файл настроек читать: указанный в командной строке (`vo мой.cfg`) или по умолчанию.
 * @param argc, argv ключи командной строки
 * @return путь к файлу
 */
static std::string config_path(int argc, char **argv)
{
    for (int i = 1; i < argc; i++)
        if (is_cfg(argv[i])) return argv[i];
    return default_config();
}

/**
 * @brief Прочитать файл настроек: слова через пробелы и переводы строк, # — комментарий до конца строки.
 * @param path путь к файлу
 * @param[out] out слова по порядку (добавляются в конец)
 * @return 0 — прочитан, -1 — не открылся
 */
static int read_config(const std::string &path, std::vector<std::string> &out)
{
    FILE *f = fopen(path.c_str(), "r");
    if (!f) return -1;
    std::string tok;
    int c, comment = 0;
    while ((c = fgetc(f)) != EOF) {
        if (comment) { if (c == '\n') comment = 0; continue; }
        if (c == '#') { comment = 1; continue; }
        if (isspace(c)) { if (!tok.empty()) { out.push_back(tok); tok.clear(); } continue; }
        tok += (char)c;
    }
    if (!tok.empty()) out.push_back(tok);
    fclose(f);
    return 0;
}

/**
 * @brief Разобрать ключи (из файла и командной строки) и записать их в настройки.
 *
 * Имена ключей можно писать с одним или двумя минусами (`-fq` = `--fq`), как в vo_desktop.cfg.
 * Переключатели (`-s -cpu -small -color`) понимают «1/0» после себя: `-small 0` — выключить.
 * @param args          слова по порядку; более поздние побеждают
 * @param[out] stream   ключ -s: отладочное видео
 * @param[out] use_cpu  ключ -cpu: всё на процессоре
 * @param[out] small    ключ -small: кадр 320×180
 * @param[out] color    ключ -color: не включать ч/б режим камеры
 * @return 0 — всё понятно, -1 — неизвестный ключ или нет значения
 */
static int apply_args(const std::vector<std::string> &args, int &stream, int &use_cpu, int &small, int &color)
{
    FeatureParams *fp = features_params();
    TrackerParams *tp = tracker_params();
    for (size_t i = 0; i < args.size(); i++) {
        std::string k = args[i];
        if (k.size() < 2 || k[0] != '-') { fprintf(stderr, "vo: unexpected word '%s'\n", k.c_str()); return -1; }
        k = k.substr(k[1] == '-' ? 2 : 1);      // «--fq» и «-fq» — одно и то же
        int has_val = i + 1 < args.size();
        // Переключатель: «-small» или «-small 1» — включить, «-small 0» — выключить.
        int *sw = k == "s" ? &stream : k == "cpu" ? &use_cpu : k == "small" ? &small : k == "color" ? &color : NULL;
        if (sw) {
            *sw = 1;
            if (has_val && (args[i + 1] == "0" || args[i + 1] == "1")) *sw = args[++i] == "1";
            continue;
        }
        if (!has_val) { fprintf(stderr, "vo: key -%s needs a value\n", k.c_str()); return -1; }
        const char *v = args[++i].c_str();
        int parsed=tracker_option(k.c_str(),v);
        if (parsed<0) { fprintf(stderr,"vo: invalid -%s value %s\n",k.c_str(),v); return -1; }
        if (parsed) continue;
        if      (k == "fq")    fp->quality = (float)atof(v);
        else if (k == "fcq")   fp->cell_quality = (float)atof(v);
        else if (k == "feig")  fp->min_eig = (float)atof(v);
        else if (k == "fdw")   fp->detect_w = atoi(v);
        else if (k == "fedge") fp->edge_ratio = (float)atof(v);
        else if (k == "rotmax" || k == "rot-max")       tp->rot_max_deg = (float)atof(v);
        else if (k == "minkeep" || k == "min-keep")     tp->min_keep = atoi(v);
        else if (k == "shiftfrac" || k == "shift-frac") tp->shift_frac = (float)atof(v);
        else if (k == "dbg-kbps")  dbg_kbps = atoi(v);
        else if (k == "rec")       rec_dir = v;
        else if (k == "rec-kbps")  rec_kbps = atoi(v);
        else if (k == "rec-points") rec_points = atoi(v);
        else if (k == "mav")       mav_dev = v;
        else if (k == "mav-baud")  mav_baud = atoi(v);
        else if (k == "mav-tilt")  mav_tilt = atoi(v);
        else if (k == "mav-yaw")   mav_yaw = atoi(v);
        else if (k == "mav-yaw-sign") mav_yaw_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "mav-heading") mav_heading = atoi(v);
        else if (k == "mav-roll-sign")  mav_roll_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "mav-pitch-sign") mav_pitch_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "cam-hfov")  cam_hfov = (float)atof(v);
        else if (k == "track-h0")  track_h0 = (float)atof(v);
        else if (k == "track-alt") track_alt = (float)atof(v);
        else if (k == "fill-async") tp->fill_async = atoi(v);
        else if (k == "auto-tune") tp->auto_tune = atoi(v);
        else if (k == "rve-mineig") rve_lk_set_min_eig(atoi(v));
        else { fprintf(stderr, "vo: unknown key -%s\n", k.c_str()); return -1; }
    }
    // В stderr: при -s stdout занят видео (и ещё не перенаправлен).
    fprintf(stderr, "vo: settings: small %d, cpu %d, color %d | points: fdw %d, fq %g, fcq %g, feig %g, fedge %g"
           " | ref frame: rot-max %g, min-keep %d, shift-frac %g, fill-async %d, auto-tune %d | debug video %d kbit/s\n", small, use_cpu, color,
           fp->detect_w, fp->quality, fp->cell_quality, fp->min_eig, fp->edge_ratio,
           tp->rot_max_deg, tp->min_keep, tp->shift_frac, tp->fill_async, tp->auto_tune, dbg_kbps);
    fprintf(stderr,"vo: mode=%s phase_width=%d height_low=%.2f height_high=%.2f | imu tilt=%d yaw=%d heading=%d\n",
            tp->algorithm==VO_HEIGHT?"height":tp->algorithm==VO_PHASE?"phase":"klt",
            tp->phase_width,tp->height_threshold-1,tp->height_threshold+1,mav_tilt,mav_yaw,mav_heading);
    return 0;
}

/**
 * @brief Точка входа: камера → серый кадр (1920×1080 или 320×180) → KLT по многим точкам +
 *        RANSAC → путь → (с -s) видео в stdout.
 * @param argc число аргументов
 * @param argv аргументы (дополняют и перекрывают файл vo.cfg): `-s` — отладочное видео, `-cpu` —
 *             подготовка кадра и KLT на процессоре (без RGA и RVE, для сравнения), `-small` —
 *             обработка в уменьшенном кадре 320×180, `имя.cfg` — другой файл настроек; остальное — см. vo.cfg
 * @return 0 — нормальное завершение, 1 — ошибка
 */
int main(int argc, char **argv)
{
    int stream = 0, use_cpu = 0, small = 0, color = 0;
    // Настройки: сначала из файла vo.cfg (лежит рядом с программой, на плате /userdata/vo.cfg),
    // потом ключи командной строки — они идут позже и поэтому побеждают.
    std::vector<std::string> args;
    std::string cfg = config_path(argc, argv);
    if (read_config(cfg, args) == 0) fprintf(stderr, "vo: config %s\n", cfg.c_str());
    else if (cfg != default_config()) { fprintf(stderr, "vo: cannot read config %s\n", cfg.c_str()); return 1; }
    for (int i = 1; i < argc; i++)
        if (!is_cfg(argv[i])) args.push_back(argv[i]);
    if (apply_args(args, stream, use_cpu, small, color) < 0) return 1;
    int out_w = small ? SMALL_W : CAM_W;    // размер кадра, который получает алгоритм
    int out_h = small ? SMALL_H : CAM_H;
    tracker_set_focal(out_w / (2.0*tan(cam_hfov*M_PI/360.0)));
    tracker_params()->heading_imu=mav_heading;
    int dbg_w = DBG_W, dbg_h = DBG_H;       // размер отладочного видео
    FILE *rec_video = NULL;
    if (!rec_dir.empty()) {
        // Запись полёта — сырой полный кадр из ячейки RVE; с -s кодер занят отладочным видео.
        if (stream || small || use_cpu) {
            fprintf(stderr, "vo: -rec works only without -s, -small, -cpu\n");
            return 1;
        }
        std::string vpath = rec_dir + "/video.h264", cpath = rec_dir + "/frames.csv";
        rec_video = fopen(vpath.c_str(), "wb");
        rec_csv = fopen(cpath.c_str(), "w");
#ifdef VO_USE_CCORR
        if (!ccorr_trace_open(rec_dir.c_str())) return 1;
#endif
        rec_index=fopen((rec_dir+"/video_index.csv").c_str(),"w");
        h264enc_set_index(rec_index);
        if (!rec_video || !rec_csv || !rec_index) {
            fprintf(stderr, "vo: cannot write to %s: %s\n", rec_dir.c_str(), strerror(errno));
            return 1;
        }
        fprintf(rec_csv, "frame,t,rec,mode,x,y,psi_deg,points,tracked,inliers,cells,refs,ref_why,noise,feig,fdw,ms_prep,ms_vo,"
                         "roll_deg,pitch_deg,yaw_deg,alt_rel_m,mav_age_ms,algorithm,phase_response,phase_overlap,phase_crop,phase_psr,phase_ms,initialized,no_height,capture_ns,fc_boot_s,sync_valid,sync_offset_s,sync_rtt_s,sync_epoch,att_boot_ms,pos_boot_ms,att_receive_t,pos_receive_t,att_alignment,pos_alignment,att_used_boot_s,pos_used_boot_s\n");
        // Трекер в метрах — отдельный маленький файл: по нему веб-интерфейс строит маршрут.
        track_csv = fopen((rec_dir + "/track.csv").c_str(), "w");
        if (track_csv) {
            fprintf(track_csv, "# hfov_deg=%.1f h0_m=%.2f alt_default_m=%.1f frame_w=%d\n",
                    cam_hfov, track_h0, track_alt, small ? SMALL_W : CAM_W);
            fprintf(track_csv, "t,mode,x_m,y_m,dist_m,h_m,h_src\n");
        }
        // Снимки трекера (точки и состояние) — для отладочного видео, которое потом собирает ПК.
        if (rec_points && snaplog_open((rec_dir + "/points.bin").c_str(), out_w, out_h) < 0)
            fprintf(stderr, "vo: cannot write points.bin, going on without it\n");
        stream_out = rec_video;             // поток кодера пишет в файл, а не в stdout
        dbg_w = out_w;                      // кодер — на полный кадр
        dbg_h = out_h;
        dbg_kbps = rec_kbps;
    }

    signal(SIGINT, on_signal);      // Ctrl+C
    signal(SIGTERM, on_signal);     // kill / killall
    signal(SIGPIPE, on_signal);     // ПК закрыл соединение — выходим, а не падаем

    if (stream) {
        if (isatty(STDOUT_FILENO)) {
            fprintf(stderr, "vo -s: stdout is a terminal, run it via scripts/stream.sh\n");
            return 1;
        }
        // stdout занят видео. Копию настоящего stdout (dup) оставляем для видео, а дескриптор 1
        // направляем в stderr (dup2): теперь все printf — и наши, и библиотек — идут в stderr.
        stream_out = fdopen(dup(STDOUT_FILENO), "wb");
        dup2(STDERR_FILENO, STDOUT_FILENO);
    }
    printf("vo: OpenCV %s, frame %dx%d, prep on %s, KLT on %s, debug video %s%s%s\n", CV_VERSION,
           out_w, out_h, use_cpu ? "CPU" : "RGA", use_cpu ? "CPU" : "RVE",
           stream ? "on" : "off", rec_dir.empty() ? "" : ", recording to ", rec_dir.c_str());
    int encode = stream || !rec_dir.empty();    // кодер нужен: отладочное видео или запись полёта

    // UART не зависит от камеры. Освободить его нужно и при раннем выходе из main.
    if (mav_dev == "/dev/ttyS3" || m01_start("/dev/ttyS3") != 0) {
        fprintf(stderr, "vo: JC02-1 unavailable (UART3 conflict or thread startup error)\n");
    } else if (atexit(m01_stop) != 0) {
        m01_stop();
        fprintf(stderr, "vo: cannot register M01 shutdown\n");
    }

    // Полётный контроллер (MAVLink): не открылся — не беда, летим без него (видео важнее).
    int mav_on = 0;
    FILE *mav_log = NULL;
    if (!mav_dev.empty()) {
        mav_set_signs(mav_roll_sign, mav_pitch_sign);     // знаки — до приёма, чтобы все записи были уже исправлены
        mav_on = mav_open(mav_dev.c_str(), mav_baud) == 0;
        if (!mav_on) fprintf(stderr, "vo: flight controller port %s not opened, going on without it\n", mav_dev.c_str());
        else printf("vo: flight controller (MAVLink) on %s at %d baud\n", mav_dev.c_str(), mav_baud);
        if (mav_on && mav_yaw) {
            // Для фазы курс задаёт поворот приращения в общие оси; для KLT
            // -mav-heading включает курс всего пути. Наклоны отдельно включает -mav-tilt.
            tracker_params()->heading_imu = mav_heading;

            printf("vo: flight controller yaw -> tracker (sign %+d), path heading from %s\n", mav_yaw_sign,
                   mav_heading ? "the flight controller" : "the image");
        }
        if (mav_on && !rec_dir.empty()) {
            mav_log = fopen((rec_dir + "/mav.csv").c_str(), "w");
            mav_set_log(mav_log);
        }
    }

    if (RK_MPI_SYS_Init() != RK_SUCCESS) { fprintf(stderr, "RK_MPI_SYS_Init failed\n"); return 1; }

    // RVE: экземпляр для кадра алгоритма и (на полном кадре) для его маленькой копии ×1/6 —
    // по ней трекер грубо оценивает большие сдвиги, когда точной подсказки нет.
    int stride = camera_open();
    // Камера только что включилась: ставим чёрно-белый режим (цвет алгоритму не нужен, а без
    // ИК-фильтра сенсору больше света). Не получилось — не страшно, работаем в цвете.
    if (stride >= 0 && !color && camera_set_mono(1) < 0)
        fprintf(stderr, "vo: camera stays in color mode\n");
    RveLk *lk = NULL, *lk_small = NULL;
    if (stride >= 0 && rga_prep_open(CAM_W, CAM_H, stride / 2, out_w, out_h) == 0) {
        lk = rve_lk_open(out_w, out_h);
        if (out_w >= 960) lk_small = rve_lk_open(out_w / 6, out_h / 6);
    }
    if (stride < 0 || !lk || (out_w >= 960 && !lk_small) ||
        (encode && h264enc_open(dbg_w, dbg_h, dbg_kbps) < 0)) {
        h264enc_close();
        rve_lk_close(lk_small);
        rve_lk_close(lk);
        rga_prep_close();
        camera_close();
        RK_MPI_SYS_Exit();
        return 1;
    }

    if (use_cpu)
        tracker_use_rve(NULL, NULL);
    else
        tracker_use_rve(lk, lk_small);

    pthread_t th, th_draw;
    if (encode) pthread_create(&th, NULL, stream_thread, NULL);    // сжатие и отправка/запись видео
    if (stream) pthread_create(&th_draw, NULL, draw_thread, NULL); // рисование пометок (только -s)

    cv::Mat y_full(CAM_H, CAM_W, CV_8UC1);  // яркость полного кадра 1920×1080 (только для -cpu)
    cv::Mat cpu_gray(out_h, out_w, CV_8UC1);// кадр алгоритма в режиме -cpu

    int    frame = 0, frames_in_sec = 0;    // всего кадров / кадров за текущую секунду
    double t_last = now_sec();              // начало текущей секунды
    double t_work = 0, t_klt = 0;           // суммарное время подготовки / KLT за секунду
    double fps = 0;                         // последний измеренный fps (для подписи на картинке)
    double ms[2] = { 0, 0 };                // последние средние времена подготовки и KLT, мс

    while (running) {
        // 1. Захват: ждём кадр. Пока буфер у нас, камера пишет в другие буферы.
        int idx = camera_wait();
        if (idx < 0) {
            if (running) perror("camera_wait");
            break;
        }
        double t_frame = camera_time(idx);  // когда кадр снят — для скорости и прогноза

        // 2. Подготовка: UYVY 1920×1080 → серый кадр алгоритма.
        double t0 = now_sec();
        cv::Mat gray;
        int gray_slot;                      // ячейка RVE с кадром или -1 (режим -cpu)
        if (!use_cpu) {
            // RGA читает кадр прямо из буфера камеры и пишет его сразу в ячейку RVE —
            // в ту, где не лежит опорный кадр трекера. Ничего не копируется.
            int slot = tracker_next_slot();
            int ok = rga_prep_run(camera_fd(idx), rve_lk_slot_fd(lk, slot)) == 0;
            camera_put(idx);
            if (!ok) break;
            gray = rve_lk_slot_mat(lk, slot);   // процессор «смотрит» на ту же память
            gray_slot = slot;
        } else {
            // Процессор. UYVY: на 2 пикселя 4 байта U Y0 V Y1. Если смотреть на кадр как на
            // 2-канальную картинку, яркость Y — это канал 1. cv::Mat здесь не копирует данные,
            // а «смотрит» прямо на буфер камеры.
            cv::Mat uyvy(CAM_H, CAM_W, CV_8UC2, (void *)camera_ptr(idx), stride);
            cv::extractChannel(uyvy, y_full, 1);
            camera_put(idx);                // яркость скопирована — буфер сразу назад камере
            if (small)      // INTER_AREA усредняет пиксели — лучший способ уменьшения без «лесенки»
                cv::resize(y_full, cpu_gray, cpu_gray.size(), 0, 0, cv::INTER_AREA);
            else
                y_full.copyTo(cpu_gray);
            gray = cpu_gray;
            gray_slot = -1;
        }
        t_work += now_sec() - t0;

        // 3. Алгоритм: точки, KLT, RANSAC, путь.
#ifdef VO_USE_CCORR
        ccorr_trace_frame(frame);
#endif
        double t1 = now_sec();
        ImuSample imu = {};
        double height=mav_dev.empty()?track_alt:NAN;
        MavState frame_mav={};
        if (mav_on) mav_get_frame(&frame_mav,t_frame);
        if (mav_on) {
            const MavState &s=frame_mav;
            double now=now_sec();
            if (s.t_pos>0 && (s.sync_valid || (now-s.t_pos>=0 && now-s.t_pos<2.0)) && std::isfinite(s.alt_rel))
                height=std::max(0.1,(double)s.alt_rel+track_h0);
            if ((mav_yaw || mav_tilt) && s.t_att>0 && (s.sync_valid || (now-s.t_att>=0 && now-s.t_att<0.2))) {
                // Знаки крена/тангажа уже применены при приёме MAVLink.
                double yaw=unwrap_yaw(s.yaw);
                imu={1,mav_tilt?s.roll:0,mav_tilt?s.pitch:0,mav_yaw?mav_yaw_sign*yaw:0};
            }
        }
        M01History laser;
        m01_frame_history(t_frame, &laser);
        double laser_height = m01_recent_scale(&laser, t_frame);
        if (std::isfinite(laser_height)) height = laser_height;
        tracker_update(gray,gray_slot,t_frame,imu.valid?&imu:NULL,height,m01_spot(gray));
        t_klt += now_sec() - t1;
        track_update(tracker_state(), t_frame, frame, out_w, laser);     // путь в метрах (и строка в track.csv)
        // Показания контроллера для веб-интерфейса (вкладка «Плата»), 5 раз в секунду — файл в ОЗУ.
        if (mav_on && frame % 6 == 0) mav_write_live(MAV_LIVE_PATH, "vo");

        // 4. Отладочное видео (не ждёт кодер).
        if (stream)
            send_debug_frame(gray, gray_slot >= 0 ? rve_lk_slot_fd(lk, gray_slot) : -1, frame, fps, ms);

        // 4б. Запись полёта: сырой кадр в видео и строка журнала (на диск — раз в секунду, ниже).
        if (rec_csv) {
            int recorded = record_frame(rve_lk_slot_fd(lk, gray_slot), out_w, out_h, frame, t_frame);
            const TrackerState *tr = tracker_state();
            static const char *mn[] = { "OK", "PRED", "LOST" };
            // Углы и высота контроллера на момент кадра (и насколько они свежие) — пусто, если их нет.
            char mv[96] = ",,,,";
            if (mav_on) {
                const MavState &s=frame_mav;
                if (s.t_att > 0)
                    snprintf(mv, sizeof(mv), "%.2f,%.2f,%.2f,%s,%.0f", s.roll * 57.29578f, s.pitch * 57.29578f,
                             s.yaw * 57.29578f, s.t_pos > 0 ? cv::format("%.2f", s.alt_rel).c_str() : "",
                             (now_sec() - s.t_att) * 1000);
            }
            fprintf(rec_csv, "%d,%.4f,%d,%s,%.2f,%.2f,%.3f,%d,%d,%d,%d,%d,%s,%.2f,%.3g,%d,%.1f,%.1f,%s,%s,%.4f,%.4f,%.4f,%.2f,%.3f,%d,%d,%llu,%.9f,%d,%.9f,%.6f,%u,%u,%u,%.9f,%.9f,%d,%d,%.9f,%.9f\n",
                    frame, t_frame, recorded, mn[tr->mode], tr->X, tr->Y, tr->psi * 180 / 3.14159265,
                    tr->points, tr->tracked, tr->m.inliers, tr->cells, tr->refs,
                    tr->ref_age == 0 && tr->ref_why ? tr->ref_why : "-", tr->noise, tr->feig, tr->fdw,
                    (t1 - t0) * 1000, (now_sec() - t1) * 1000, mv,tr->algorithm==VO_PHASE?"phase":"klt",
                    tr->phase.response,tr->phase.overlap,tr->phase.crop,tr->phase.psr,tr->phase.ms,
                    tr->initialized,tr->no_height,(unsigned long long)llround(t_frame*1e9),
                    frame_mav.sync_valid?t_frame+frame_mav.sync_offset:NAN,frame_mav.sync_valid,
                    frame_mav.sync_offset,frame_mav.sync_rtt,frame_mav.sync_epoch,
                    frame_mav.att_boot_ms,frame_mav.pos_boot_ms,frame_mav.t_att,frame_mav.t_pos,
                    frame_mav.att_alignment,frame_mav.pos_alignment,frame_mav.att_used_boot_s,frame_mav.pos_used_boot_s);
            // Снимок трекера для отладочного видео (ПК нарисует его поверх сырого видео тем же кодом, что в вебе).
            SnapExtra ex;
            ex.fps = (float)fps;
            ex.ms_prep = (float)((t1 - t0) * 1000);
            ex.ms_vo = (float)((now_sec() - t1) * 1000);
            ex.tk_x = (float)tk.x; ex.tk_y = (float)tk.y; ex.tk_dist = (float)tk.dist; ex.tk_h = (float)tk.h;
            ex.roll = ex.pitch = ex.alt_rel = NAN;
            if (mav_on) {
                const MavState &s=frame_mav;
                if (s.t_att > 0) { ex.roll = s.roll * 57.29578f; ex.pitch = s.pitch * 57.29578f; }
                if (s.t_pos > 0) ex.alt_rel = s.alt_rel;
            }
            snaplog_write(frame, recorded, t_frame, ex);
        }

        // Раз в секунду — статистика.
        frame++;
        frames_in_sec++;
        double t = now_sec();
        if (t - t_last >= 1.0) {
            const TrackerState *ts = tracker_state();
            fps = frames_in_sec / (t - t_last);
            ms[0] = t_work * 1000 / frames_in_sec;
            ms[1] = t_klt * 1000 / frames_in_sec;
            static const char *mode_name[] = { "OK", "PRED", "LOST" };
            printf("frame %d: %.1f fps, prep %.1f ms, vo %.2f ms (klt %.1f ransac %.1f fill %.1f bg %.1f) | "
                   "pts %d klt %d inl %d new %d feig %.2g fdw %d noise %.1f %s | path X %+.1f Y %+.1f psi %+.2f deg | pred %d lost %d | ref #%d age %d %s\n",
                   frame, fps, ms[0], ms[1], ts->ms_klt, ts->ms_ransac, ts->ms_fill, ts->ms_fill_bg,
                   ts->points, ts->tracked, ts->m.inliers, ts->added, ts->feig, ts->fdw, ts->noise, mode_name[ts->mode],
                   ts->X, ts->Y, ts->psi * 180 / 3.14159265, ts->frames_pred, ts->frames_lost,
                   ts->refs, ts->ref_age, ts->ref_why ? ts->ref_why : "-");
            if (mav_on) {       // контроллер: углы, высота, сколько пакетов (видно, жива ли связь)
                MavState s;
                mav_get(&s);
                printf("     mav: msgs %u crc err %u att %u | roll %+.1f pitch %+.1f yaw %+.1f deg | alt %.1f m | "
                       "gps fix %d sats %d\n", s.n_msgs, s.n_crc_err, s.n_att, s.roll * 57.29578f, s.pitch * 57.29578f,
                       s.yaw * 57.29578f, s.alt_rel, s.fix, s.sats);
            }
            printf("     track: X %+.1f m Y %+.1f m | from start %.1f m | path %.1f m | H %.1f m (%s)\n",
                   tk.x, tk.y, sqrt(tk.x * tk.x + tk.y * tk.y), tk.dist, tk.h, tk.src);
            fflush(stdout);     // сразу вывести строку (по ssh вывод иначе копится в буфере)
            if (rec_csv) {      // журнал полёта — на диск раз в секунду (обрыв питания — потеря ≤ 1 с)
#ifdef VO_USE_CCORR
                ccorr_trace_flush();
#endif
                fflush(rec_csv);
                fsync(fileno(rec_csv));
            }
            if (track_csv) {
                fflush(track_csv);
                fsync(fileno(track_csv));
            }
            snaplog_sync();     // points.bin — тоже раз в секунду
            frames_in_sec = 0;
            t_work = 0;
            t_klt = 0;
            t_last = t;
        }
    }

    // Остановка: будим поток видео, ждём его завершения и только потом закрываем кодер.
    running = 0;
    if (stream) {
        pthread_mutex_lock(&dbg_mtx);
        pthread_cond_signal(&dbg_cv);       // разбудить поток рисования — он увидит running = 0
        pthread_mutex_unlock(&dbg_mtx);
        pthread_join(th_draw, NULL);
    }
    if (encode) {
        h264enc_stop();
        pthread_join(th, NULL);
        h264enc_close();
    }
    if (mav_on) { mav_close(); unlink(MAV_LIVE_PATH); }    // vo вышла — показаний больше нет
    if (mav_log) fclose(mav_log);
    if (rec_index) { fflush(rec_index); fsync(fileno(rec_index)); fclose(rec_index); }
#ifdef VO_USE_CCORR
    ccorr_trace_close();
#endif
    if (rec_csv) { fflush(rec_csv); fsync(fileno(rec_csv)); fclose(rec_csv); }
    if (track_csv) { fflush(track_csv); fsync(fileno(track_csv)); fclose(track_csv); }
    snaplog_close();
    if (rec_video) { fflush(rec_video); fsync(fileno(rec_video)); fclose(rec_video); }
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    rga_prep_close();
    camera_close();
    RK_MPI_SYS_Exit();
    printf("vo: stopped after %d frames\n", frame);
    return 0;
}
