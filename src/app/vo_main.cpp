/**
 * @file vo_main.cpp
 * @brief Бортовой регистратор визуальной одометрии (ФК, KLT или ZNCC).
 * Камера выдаёт UYVY. RGA выделяет яркость в DMA-буфер, выбранный трекер
 * измеряет сдвиг, а MetricTrack использует дальномер или высоту контроллера для масштаба.
 * С ключом `-s` кадр камеры 1920×1080 с цветными пометками
 *     сжимается аппаратным кодером H.265 (h265enc.cpp) и пишется в stdout.
 *
 * Настройки: файл `vo.cfg` рядом с программой (в проекте — vo.cfg в корне, скрипты deploy/stream
 * копируют его в /userdata/vo.cfg), потом ключи командной строки — они побеждают.
 *
 * Запуск:
 *  - на плате: `./vo` — только статистика раз в секунду; `./vo -cpu` — подготовка яркости на процессоре;
 *    `./vo -small` — обработка в уменьшенном кадре 320×180;
 *    `./vo -color` — не включать на камере
 *    чёрно-белый режим (по умолчанию включается: цвет не нужен, а сенсору без ИК-фильтра больше света);
 *  - с ПК:     `./scripts/stream.sh` — то же плюс окно ffplay с отладочным видео
 *    (внутри: `ssh luckfox /userdata/vo -s | ffplay ...`).
 *
 * С ключом `-s` в stdout идёт только видео, а все сообщения программы — в stderr.
 * Остановка: Ctrl+C (или закрыть окно ffplay).
 *
 * Запись полёта через `./vo -rec ПАПКА` (без -s, -small, -cpu). Журналы идут в flight.bin.
 * Файлы после восстановления на ПК через tools/flight_unpack.py либо сразу при -rec-binary 0
 *  - `video.h265` — СЫРОЕ видео камеры (серый кадр алгоритма 1920×1080 без пометок, H.265 аппаратным кодером,
 *    -rec-kbps, по умолчанию 4000 кбит/с): потом его можно сколько угодно раз прогонять на стенде (vo_desktop);
 *  - `frames.csv` — по строке на обработанный кадр: время кадра, режим, путь, точки, шум, попал ли кадр в видео;
 *  - `points.bin` — снимок трекера на каждый обработанный кадр (точки, состояние, метры, контроллер; snaplog.h): по нему
 *    ПК (`flight_render`) собирает отладочное видео «как в вебе» из сырого видео;
 *  - `track.csv` — **трекер в метрах**, строка на кадр: смещение от точки включения по X (вправо по кадру) и Y
 *    (к верхнему краю кадра), пройденный путь, высота. Метры = приращение пути vo в пикселях × H / f, где
 *    H — подтверждённая дальность JC02-1 или свежая относительная высота ФК, f — фокусное в пикселях из угла обзора -cam-hfov.
 * Данные передаются писателю в ОЗУ. По умолчанию он раз в секунду запускает синхронизацию файловой системы. «Голый» H.265 (не MP4) не портится от обрыва. Запускает обычно scripts/board/flight_run.sh.
 *
 * Полётный контроллер: `-mav /dev/ttyS0 -mav-baud 115200` — приём MAVLink процессом flight_controller: крен, тангаж, курс,
 * высота, GPS. При записи полёта — `mav.csv` (все сообщения) и углы/высота в каждой строке frames.csv. Углы передаются трекеру на момент кадра. Порт не открылся — vo работает дальше без контроллера.
 */
#include "../record/flight_codec.h"
#include "../record/record_io.h"
#include "../record/record_ipc.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <string>
#include <vector>
#include "metric_track.h"
#include "phase_heading.h"
#include "vo_session.h"
#include <atomic>
#include <mutex>
#include <condition_variable>
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"
#include <inttypes.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "rk_mpi_sys.h"
#include "camera.h"
#include "imx290_ae.h"
#include "h265enc.h"
#include "overlay.h"
#include "tracker.h"
#include "snaplog.h"
#ifdef VO_PHASE_TRACE
#include "phase_trace.h"
#include "phase_masked.h"
#include "../vo_phase/phase_pyramid.h"
#endif
#include "rga_prep.h"
#include "tracker_frames.h"
#include "vo_arguments.h"
#include <sys/prctl.h>

#include "../flight_controller/fc_client.h"
#include "../external_nav/odometry.h"
#include "m01.h"
#include "../ipc/range_addr.h"
#include "../rangefinder/range_sensor.h"
#include "laser_spot.h"
#include "../vo_phase/phase_profile.h"

#define SMALL_W  320    ///< ширина кадра алгоритма с ключом -small (1920 / 6)
#define SMALL_H  180    ///< высота кадра алгоритма с ключом -small (1080 / 6)
#define TEXT_LINES 6    ///< строк текста на отладочном видео
#define TEXT_EVERY 6    ///< перерисовывать текст раз в столько кадров (5 раз в секунду)

static_assert(std::atomic<bool>::is_always_lock_free, "signal-safe stop flag");
static std::atomic<bool> running{true};    ///< 1 — работаем, 0 — пора выходить
static bool output_failed; ///< Пишет поток кодера, читает main после pthread_join.
static FILE        *stream_out = NULL;  ///< настоящий stdout — сюда идёт видео (ключ -s)
static int          dbg_kbps = 8000;    ///< битрейт отладочного видео, кбит/с (ключ -dbg-kbps)
static std::string  rec_dir;            ///< папка записи полёта (ключ -rec), пусто — не писать
static bool rec_binary = true; ///< Сохранять каналы в flight.bin.
static bool rec_sensors = false; ///< Доставлять журналы служб в общий писатель.
static unsigned rec_batch_ms = 0; ///< Ноль выбирает штатное кольцо.
static unsigned rec_sync_ms = 1000; ///< Период syncfs при записи.
static int          rec_kbps = 4000;    ///< битрейт записи полёта, кбит/с (ключ -rec-kbps)
static int          rec_points = 1;     ///< 1 — писать points.bin (снимки трекера для отладочного видео; ключ -rec-points)
static FILE *rec_index=NULL; ///< подтверждённый индекс видео
static FILE        *rec_csv = NULL;     ///< покадровый журнал полёта (frames.csv)
static std::string  mav_dev;            ///< порт полётного контроллера (ключ -mav), пусто — без контроллера
static int          mav_baud = 115200;  ///< его скорость, бод (ключ -mav-baud)
static int          mav_tilt = 0;       ///< 1 — учитывать крен/тангаж (после проверки осей камеры).
static int          mav_yaw = 0;        ///< 1 — курс контроллера в трекер для компенсации вращения камеры (ключ -mav-yaw)
static int          mav_yaw_sign = 1;   ///< знак курса контроллера относительно курса vo (ключ -mav-yaw-sign, ±1)
static int          mav_roll_sign = 1;  ///< знак крена контроллера (ключ -mav-roll-sign, ±1): +1 — крен вправо положителен
static int          mav_pitch_sign = 1; ///< знак тангажа контроллера (ключ -mav-pitch-sign, ±1): +1 — нос вверх положителен

static std::string camera_model = "imx462"; ///< Профиль CSI, выбираемый при загрузке платы.
static bool phase_undistort = false; ///< Коррекция малой яркости вне ортопроекции.
static bool phase_ortho = false; ///< Ортокарта на горизонтальную землю для IMX290.
static std::string lens_imx290 = "0", lens_imx462 = "0"; ///< Профили KLT из vo.cfg.
static float imx290_hfov = 83.0f; ///< Номинальный горизонтальный угол штатной оптики Waveshare.
static float        cam_hfov = 90.0f;   ///< угол обзора объектива по ширине кадра, градусы (ключ -cam-hfov) — для метров
static float        track_h0 = 0.3f;    ///< высота камеры над землёй на стоянке, м (ключ -track-h0): + к высоте контроллера
static FILE        *track_csv = NULL;   ///< трекер в метрах (track.csv в папке полёта)
static int mav_odometry=0; ///< 0 — выключено, 1 — ODOMETRY, 2 — VISION_POSITION_DELTA.
static BodyDelta body_delta{}; ///< Движение с последней закрытой выдачи в корпусе.
static OdometryState odom_state{}; ///< История скорости для MAVLink.
static OdometryPacket odom_packet{}; ///< Последний результат текущей выдачи MetricTrack.
static bool odom_ready=false; ///< Новое достоверное измерение в этой итерации.

static double now_sec(void);            // время, с (определена ниже)

/** @brief Пишет окончательное решение по кадру; время строки — время экспозиции.
 * @param[in] r Шаг, его масштаб и накопленная траектория.
 */
static void write_metric(const MetricResult &r)
{
    if (mav_odometry==1) odom_ready=odometry_step(odom_state,r,odom_packet);
    if (mav_odometry==2) body_delta_add(body_delta,r);
    static const char *modes[] = {"OK","PRED","LOST"};
    if (track_csv)
        LOG_ROW(track_csv,Track,
                r.t,modes[r.mode],r.x,r.y,r.dist,r.h,r.src,r.frame,r.laser_m,r.fc_m,r.reason,
                (unsigned long long)r.laser_session,(unsigned long long)r.laser_seq,r.recent_laser_m,r.frame_fc_m,r.laser_vertical_m,r.laser_zero_m,
                "optical",r.x,r.y,r.dist);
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
 * а главный цикл ждать не должен (он только отдаёт кадры через h265enc_commit).
 * @param arg не используется (так требует pthread_create)
 * @return всегда NULL
 */
static void *stream_thread(void *arg)
{
    (void)arg;
    prctl(PR_SET_NAME, "vo-encode");
    while (true) {
        int r = h265enc_run_once(stream_out, rec_dir.empty() ? &running : nullptr);
        if (r == 1) break;              // h265enc_stop(): программа завершается
        if (r < 0) {
            if (!rec_dir.empty()) output_failed = true;
            fprintf(stderr, "stream: write failed, stopping\n");
            running = 0;
            break;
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
// Главный поток только кладёт кадр в буфер кодера в полном разрешении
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
        if (by_rga) h265enc_buf_for_cpu(buf);
        tracker_draw(ov);
        // Полоса текста сверху: перерисовываем раз в TEXT_EVERY кадров, копируем каждый кадр.
        if (text_y.empty() || frame % TEXT_EVERY == 0)
            render_text(ov.y.cols, frame, fps, ms);
        text_y.copyTo(ov.y.rowRange(0, text_y.rows));
        text_uv.copyTo(ov.uv.rowRange(0, text_uv.rows));
        h265enc_commit(buf);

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
 * @param idx Индекс захваченного буфера камеры, остаётся у вызывающего до возврата.
 * @param stride Шаг строки UYVY в байтах.
 * @param algo_w Ширина кадра алгоритма для масштаба пометок.
 * @param use_cpu Преобразовать формат на CPU.
 * @param frame   номер кадра
 * @param fps     последний измеренный fps
 * @param ms      последние времена: подготовка и весь алгоритм, мс
 */
static void send_debug_frame(int idx, int stride, int algo_w, bool use_cpu, int frame, double fps, const double ms[2])
{
    pthread_mutex_lock(&dbg_mtx);
    int busy = dbg_busy || dbg_buf >= 0;
    pthread_mutex_unlock(&dbg_mtx);
    if (busy) return;

    cv::Mat y, uv;
    int buf = h265enc_begin(y, uv);
    if (buf < 0) return;
    static bool rga_available = true;
    bool by_rga = !use_cpu && rga_available;
    if (by_rga && !h265enc_copy_camera(buf, camera_fd(idx), stride)) {
        fprintf(stderr, "vo: preview UYVY to NV12 on RGA failed, using CPU conversion\n");
        by_rga = rga_available = false;
    }
    if (!by_rga) {
        // UYVY хранит по байту яркости и цветности на пиксель. Для NV12 берём
        // цветность каждой второй строки, сохраняя каждую строку яркости.
        cv::Mat uyvy(CAM_H, CAM_W, CV_8UC2, (void *)camera_ptr(idx), stride);
        cv::extractChannel(uyvy, y, 1);
        cv::Mat even_rows(CAM_H / 2, CAM_W, CV_8UC2, uyvy.data, 2 * stride);
        cv::Mat chroma = uv.reshape(1);
        cv::extractChannel(even_rows, chroma, 0);
    }
    tracker_snapshot();         // что рисовать — на момент этого кадра

    pthread_mutex_lock(&dbg_mtx);
    dbg_buf = buf;
    dbg_y = y;
    dbg_uv = uv;
    dbg_by_rga = by_rga;
    dbg_scale = y.cols / (float)algo_w;
    dbg_frame = frame;
    dbg_fps = fps;
    dbg_ms[0] = ms[0];
    dbg_ms[1] = ms[1];
    pthread_cond_signal(&dbg_cv);
    pthread_mutex_unlock(&dbg_mtx);
}

/** @brief Слот очереди VO с данными одной экспозиции. */
struct CaptureFrame {
    MB_BLK gray;       ///< Буфер яркости RGA с запасом под NV12.
    int frame;         ///< Сквозной номер захвата.
    int recorded;      ///< Этот же кадр передан кодеру.
    double time;       ///< Время экспозиции V4L2.
};
static CaptureFrame captures[6]; ///< Запас на короткую паузу VO, без копирования кадров процессором.
static int capture_capacity, capture_first, capture_count; ///< Выделенные слоты, начало и длина очереди.
static std::mutex capture_mutex; ///< Защищает слоты до завершения копирования RGA.
static std::condition_variable capture_ready; ///< Новый кадр либо завершение захвата.
static bool capture_done, capture_failed; ///< Завершение под мьютексом и ошибка для main после join.

/** @brief Освободить один DMA-слот при переполнении очереди (под capture_mutex).
 * @param incoming Время новой экспозиции. Удаляем кадр, соседи которого ближе всего по времени.
 */
static void make_capture_room(double incoming)
{
    int remove = 0;
    if (capture_count > 1) {
        // Сохраняем ближайший к последнему обработанному кадр при поступлении целой пачки.
        double smallest_span = INFINITY;
        for (int i = 1; i < capture_count; ++i) {
            double left = captures[(capture_first + i - 1) % capture_capacity].time;
            double right = i + 1 == capture_count ? incoming :
                           captures[(capture_first + i + 1) % capture_capacity].time;
            if (right - left < smallest_span) {
                smallest_span = right - left;
                remove = i;
            }
        }
    }
    // Переставляем только дескрипторы и метки. Последний слот достанется новой экспозиции.
    for (int i = remove; i + 1 < capture_count; ++i)
        std::swap(captures[(capture_first + i) % capture_capacity],
                  captures[(capture_first + i + 1) % capture_capacity]);
    --capture_count;
}

/** @brief Захват и запись продолжаются во время расчёта VO.
 * @param arg Не используется. @return NULL после штатной остановки или ошибки камеры/RGA.
 */
static void *capture_thread(void *arg)
{
    (void)arg;
    prctl(PR_SET_NAME, "vo-capture");
    int frame = 0, queue_drops = 0;
    unsigned previous = 0, driver_drops = 0;
    int vo_drops = 0, high_water = 0;
    while (running) {
        int idx = camera_wait(250);
        if (idx < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (idx < 0) { perror("capture: camera_wait"); capture_failed = true; break; }
        const double time = camera_time(idx);
        const unsigned sequence = camera_sequence(idx);
        if (frame) driver_drops += sequence - previous - 1;
        previous = sequence;
        std::unique_lock<std::mutex> lock(capture_mutex);
        if (capture_count == capture_capacity) {
            make_capture_room(time);
            ++vo_drops;
        }
        CaptureFrame &slot = captures[(capture_first + capture_count) % capture_capacity];
        // Этот слот пока не входит в capture_count. Поток VO может забирать предыдущие кадры.
        lock.unlock();
        int fd = RK_MPI_MB_Handle2Fd(slot.gray);
        int rc = rga_prep_run(camera_fd(idx), fd);
        if (camera_put(idx) < 0 || rc < 0) { capture_failed = true; break; }

        cv::Mat y, uv;
        int buf = h265enc_begin(y, uv);
        if (buf >= 0) {
            if (rga_scale_gray(fd, CAM_W, CAM_H, h265enc_buf_fd(buf), CAM_W, CAM_H) < 0) {
                h265enc_cancel(buf);
                capture_failed = true;
                break;
            }
            h265enc_commit(buf, frame, llround(time * 1e9), sequence);
        } else ++queue_drops;
        lock.lock();
        slot.frame = frame++;
        slot.time = time;
        slot.recorded = buf >= 0;
        ++capture_count;
        if (capture_count > high_water) high_water = capture_count;
        lock.unlock();
        capture_ready.notify_one();
    }
    {
        std::lock_guard<std::mutex> lock(capture_mutex);
        capture_done = true;
        running = false;
    }
    capture_ready.notify_one();
    fprintf(stderr, "capture: frames=%d driver_gaps=%u encoder_queue_drops=%d error=%d\n",
            frame, driver_drops, queue_drops, capture_failed);
    fprintf(stderr, "capture: VO queue peak=%d/%d dropped=%d\n", high_water, capture_capacity, vo_drops);
    return nullptr;
}

#ifdef VO_PHASE_TRACE
/** @brief Готовая к ФК экспозиция. Все координаты пятна относятся к полному кадру. */
struct PhaseExposure {
    cv::Mat small;       ///< Независимая яркость до применения маски и прогноза.
    cv::Mat patch;       ///< Независимая область исходной яркости для уточнения смещения.
    ExposureStatus exposure; ///< Копия показаний автоматики для главного потока.
    PhaseProfile profile; ///< Замеры подготовки передаются вместе с кадром.
    cv::Rect spot;       ///< Область пятна, найденная на полном кадре.
    int frame, recorded; ///< Номер захвата и признак записи в видео.
    double time;         ///< Монотонное время экспозиции.
    double prep_ms;      ///< Время обработки в потоке подготовки, мс.
    double sampled;      ///< Момент выбора телеметрии, для проверки её свежести.
    MavState mav;        ///< Ориентация и высота контроллера для этой экспозиции.
    M01History laser;    ///< Данные дальномера для этой экспозиции.
};
static constexpr int phase_capacity = 16; ///< Число готовых копий между подготовкой и трекером.
static PhaseExposure ready_phase[phase_capacity]; ///< Кольцо малых кадров перед ФК.
static int phase_first, phase_count;  ///< Начало и число опубликованных экспозиций.
static bool prepare_done, prepare_failed; ///< Конец очереди и результат подготовки.
static std::mutex phase_mutex;        ///< Только передача владения готовым слотом.
static std::condition_variable phase_ready; ///< Новый малый кадр или конец записи.
static MB_BLK prep_input;             ///< Полный DMA-буфер в работе, обменивается со слотом захвата.

/** @brief Подготовить яркость и телеметрию отдельно от захвата и ФК.
 * @param arg Не используется. @return nullptr после опустошения входной очереди или ошибки. */
static void *prepare_phase(void *arg)
{
    prctl(PR_SET_NAME, "vo-phase-prep");
    (void)arg;
    const cv::Size full(CAM_W, CAM_H);
    const cv::Size size = phase_source_size(full, tracker_params()->phase_width);
    const bool pyramid = phase_pyramid_enabled(full);
    bool use_rga = size == cv::Size(64,36) && !phase_ortho;
    int dropped = 0, peak = 0;
    PhaseExposure item{};
    while (true) {
        {
            std::unique_lock<std::mutex> lock(capture_mutex);
            capture_ready.wait(lock, []{ return capture_count || capture_done; });
            if (!capture_count) break;
            CaptureFrame &slot = captures[capture_first];
            std::swap(prep_input, slot.gray);
            item.frame = slot.frame;
            item.time = slot.time;
            item.recorded = slot.recorded;
            capture_first = (capture_first + 1) % capture_capacity;
            --capture_count;
        }
        const double start = now_sec();
        const int fd = RK_MPI_MB_Handle2Fd(prep_input);
        if (use_rga && !rga_phase_copy(fd, full, item.small)) {
            fprintf(stderr, "phase prep: RGA resize failed, switching to CPU\n");
            use_rga = false;
        }
        void *pixels = RK_MPI_MB_Handle2VirAddr(prep_input);
        if (!pixels || RK_MPI_MMZ_FlushCacheStart(prep_input,0,full.area(),RK_MMZ_SYNC_READONLY)) {
            prepare_failed = true;
            break;
        }
        cv::Mat gray(full, CV_8UC1, pixels);
        imx290_ae_update(gray.data, full.width, full.height, gray.step, item.time);
        item.profile = {};
        double stamp = phase_clock();
        item.spot = m01_spot(gray);
        item.profile.spot = phase_clock()-stamp;
        stamp = phase_clock();
        if (!use_rga) phase_resize_area(gray, item.small, size);
        // После возврата DMA-буфера камера может сразу перезаписать исходник.
        if (pyramid) gray(PHASE_PATCH).copyTo(item.patch);
        item.profile.resize = phase_clock()-stamp;
        if (RK_MPI_MMZ_FlushCacheEnd(prep_input,0,full.area(),RK_MMZ_SYNC_READONLY)) {
            prepare_failed = true;
            break;
        }
        item.exposure = imx290_ae_snapshot();
        fc_frame(&item.mav, item.time);
        m01_frame_history(item.time, &item.laser);
        item.sampled = now_sec();
        item.prep_ms = (item.sampled-start)*1000;
        {
            std::lock_guard<std::mutex> lock(phase_mutex);
            if (phase_count == phase_capacity) {
                // При длительной перегрузке ограничиваем возраст результата.
                phase_first = (phase_first + 1) % phase_capacity;
                --phase_count;
                ++dropped;
            }
            std::swap(item, ready_phase[(phase_first + phase_count) % phase_capacity]);
            peak = std::max(peak, ++phase_count);
        }
        phase_ready.notify_one();
    }
    if (prepare_failed) {
        fprintf(stderr, "phase prep: DMA cache synchronization failed\n");
        running = false;
    }
    {
        std::lock_guard<std::mutex> lock(phase_mutex);
        prepare_done = true;
    }
    phase_ready.notify_one();
    fprintf(stderr, "phase prep: ready queue peak=%d/%d dropped=%d error=%d\n",
            peak, phase_capacity, dropped, prepare_failed);
    return nullptr;
}
#endif

/**
 * @brief Разобрать ключи (из файла и командной строки) и записать их в настройки.
 *
 * Имена ключей можно писать с одним или двумя минусами (`-fq` = `--fq`), как в vo_desktop.cfg.
 * Переключатели (`-s -cpu -small -color`) понимают «1/0» после себя: `-small 0` — выключить.
 * @param args          слова по порядку; более поздние побеждают
 * @param[out] stream   ключ -s: отладочное видео
 * @param[out] use_cpu  ключ -cpu: всё на процессоре
 * @param[out] small    ключ -small: кадр 320×180
 * @param[out] ir_cut   положение ИК-фильтра: 1 — день, 0 — ночь, -1 — оставить режим камеры (старый -color)
 * @return 0 — всё понятно, -1 — неизвестный ключ или нет значения
 */
static int apply_args(const std::vector<std::string> &args, int &stream, int &use_cpu, int &small, int &ir_cut)
{
    for (size_t i = 0; i < args.size(); i++) {
        std::string k = args[i];
        if (k.size() < 2 || k[0] != '-') { fprintf(stderr, "vo: unexpected word '%s'\n", k.c_str()); return -1; }
        k = k.substr(k[1] == '-' ? 2 : 1);      // «--fq» и «-fq» — одно и то же
        int has_val = i + 1 < args.size();
        // Переключатель: «-small» или «-small 1» — включить, «-small 0» — выключить.
        int *sw = k == "s" ? &stream : k == "cpu" ? &use_cpu : k == "small" ? &small : NULL;
        if (k == "color") { // Совместимость со старыми vo.cfg: -color 1 оставлял управление камере.
            bool keep = true;
            if (has_val && (args[i+1] == "0" || args[i+1] == "1")) keep = args[++i] == "1";
            ir_cut = keep ? -1 : 0;
            continue;
        }
        if (sw) {
            *sw = 1;
            if (has_val && (args[i + 1] == "0" || args[i + 1] == "1")) *sw = args[++i] == "1";
            continue;
        }
        if (!has_val) { fprintf(stderr, "vo: key -%s needs a value\n", k.c_str()); return -1; }
        const char *v = args[++i].c_str();
        if (k == "camera") {
            if (strcmp(v, "imx290") && strcmp(v, "imx462")) {
                fprintf(stderr, "vo: -camera expects imx290 or imx462\n");
                return -1;
            }
            camera_model = v;
            continue;
        }
        if (k == "phase-ortho" || k == "phase-undistort" || k == "phase-inertial") {
            if (strcmp(v,"0") && strcmp(v,"1")) {
                fprintf(stderr,"vo: -%s expects 0 or 1\n",k.c_str());
                return -1;
            }
            if (k == "phase-ortho") phase_ortho = v[0]=='1';
            else if (k == "phase-inertial") {
                if (v[0] == '1') fprintf(stderr, "vo: ignoring obsolete -phase-inertial 1; using optical track\n");
            } else phase_undistort = v[0]=='1';
            continue;
        }
        if (k == "klt-undistort") {
            if (strcmp(v, "0") && strcmp(v, "1")) {
                fprintf(stderr, "vo: -klt-undistort expects 0 or 1\n");
                return -1;
            }
            // Ключ прежнего трекера точек. На общей сетке калибровку задают phase-ortho и phase-undistort.
            continue;
        }
        if (k == "klt-lens-imx290" || k == "klt-lens-imx462") {
            (k == "klt-lens-imx290" ? lens_imx290 : lens_imx462) = v;
            continue;
        }
        if (k == "cam-hfov-imx290") {
            char *end;
            double angle = strtod(v, &end);
            if (*end || !(angle > 0 && angle < 180)) return -1;
            imx290_hfov = angle;
            continue;
        }
        if (k == "ir-cut") {
            if (strcmp(v, "0") && strcmp(v, "1")) {
                fprintf(stderr, "vo: -ir-cut expects 0 or 1\n");
                return -1;
            }
            ir_cut = v[0] == '1';
            continue;
        }
        if (k == "rec-sensors" || k == "rec-binary") {
            if (strcmp(v, "0") && strcmp(v, "1")) {
                fprintf(stderr, "vo: invalid -%s %s\n", k.c_str(), v);
                return -1;
            }
            (k == "rec-binary" ? rec_binary : rec_sensors) = *v == '1';
            continue;
        }
        if (k == "rec-sync-ms" || k == "rec-batch-ms") {
            char *end = nullptr;
            long ms = strtol(v, &end, 10);
            if (!*v || *end || ms < (k == "rec-batch-ms" ? 0 : 1) || ms > 60000) {
                fprintf(stderr, "vo: invalid -%s %s\n", k.c_str(), v);
                return -1;
            }
            (k == "rec-sync-ms" ? rec_sync_ms : rec_batch_ms) = (unsigned)ms;
            continue;
        }
        if (k == "vo-mode") continue; // Метод уже выбран при запуске.
        int parsed=tracker_option(k.c_str(),v);
        if (parsed<0) { fprintf(stderr,"vo: invalid -%s value %s\n",k.c_str(),v); return -1; }
        if (parsed) continue;
        if (k == "dbg-kbps")  dbg_kbps = atoi(v);
        else if (k == "rec")       rec_dir = v;
        else if (k == "rec-kbps")  rec_kbps = atoi(v);
        else if (k == "rec-points") rec_points = atoi(v);
        else if (k == "mav")       mav_dev = v;
        else if (k == "mav-baud")  mav_baud = atoi(v);
        else if (k == "mav-odometry") {
            if (strcmp(v,"0") && strcmp(v,"1") && strcmp(v,"2")) {
                fprintf(stderr,"vo: -mav-odometry expects 0, 1 or 2\n");
                return -1;
            }
            mav_odometry=atoi(v);
        }
        else if (k == "mav-tilt")  mav_tilt = atoi(v);
        else if (k == "mav-yaw")   mav_yaw = atoi(v);
        else if (k == "mav-yaw-sign") mav_yaw_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "mav-roll-sign")  mav_roll_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "mav-pitch-sign") mav_pitch_sign = atoi(v) < 0 ? -1 : 1;
        else if (k == "cam-hfov")  cam_hfov = (float)atof(v);
        else if (k == "track-h0")  track_h0 = (float)atof(v);
        else if (k == "fq" || k == "fcq" || k == "feig" || k == "fdw" || k == "fedge" ||
                 k == "rotmax" || k == "rot-max" || k == "minkeep" || k == "min-keep" ||
                 k == "shiftfrac" || k == "shift-frac" || k == "fill-async" || k == "auto-tune" ||
                 k == "klt-dual-ref" || k == "rve-mineig" || k == "mav-heading") {
            if (engine_option(k, v) < 0) { fprintf(stderr, "vo: invalid -%s value %s\n", k.c_str(), v); return -1; }
        } else if (k == "track-alt") continue; // Старый конфиг с переключением по высоте.
        else { fprintf(stderr, "vo: unknown key -%s\n", k.c_str()); return -1; }
    }
    // В stderr: при -s stdout занят видео (и ещё не перенаправлен).
    fprintf(stderr, "vo: settings: %s | small %d cpu %d ir-cut %d | debug %d kbit/s\n",
            engine_name(),small,use_cpu,ir_cut,dbg_kbps);
    return 0;
}

/**
 * @brief Точка входа: камера → серый кадр (1920×1080 или 320×180) → выбранный трекер → путь → (с -s) видео в stdout.
 * @param argc число аргументов
 * @param argv аргументы (дополняют и перекрывают файл vo.cfg): `-s` — отладочное видео, `-cpu` —
 *             подготовка кадра на процессоре, `-small` —
 *             обработка в уменьшенном кадре 320×180, `имя.cfg` — другой файл настроек; остальное — см. vo.cfg
 * @return 0 — нормальное завершение, 1 — ошибка
 */
int main(int argc, char **argv)
{
    int stream = 0, use_cpu = 0, small = 0, ir_cut = 0;
    // Настройки: сначала из файла vo.cfg (лежит рядом с программой, на плате /userdata/vo.cfg),
    // потом ключи командной строки — они идут позже и поэтому побеждают.
    std::vector<std::string> args;
    if (!vo_arguments(argc, argv, args)) return 1;
    // BusyBox pidof/killall и регистратор используют имя штатной точки входа.
    if (prctl(PR_SET_NAME, "vo") < 0) { perror("prctl"); return 1; }
    if (apply_args(args, stream, use_cpu, small, ir_cut) < 0) return 1;
    if (mav_odometry && (mav_dev.empty() || !phase_ortho || !mav_yaw || !mav_tilt || strcmp(engine_name(),"phase") ||
        mav_roll_sign!=1 || mav_pitch_sign!=1 || mav_yaw_sign!=1 || mav_baud<115200)) {
        fprintf(stderr,"vo: -mav-odometry requires ortho-phase, mav-yaw, mav-tilt, FRD signs +1 and MAVLink >=115200\n");
        return 1;
    }
    signal(SIGINT, on_signal);      // Ctrl+C
    signal(SIGTERM, on_signal);     // kill / killall
    signal(SIGPIPE, on_signal);     // ПК закрыл соединение — выходим, а не падаем

    VoSession session;
    if (!session.acquire(CAMERA_SESSION_LOCK, rec_dir.c_str())) return 1;
    if (!camera_profile_ready(camera_model.c_str())) return 1;
    if (camera_model == "imx290") cam_hfov = imx290_hfov;
    fprintf(stderr, "vo: camera %s, horizontal FOV %.2f deg\n", camera_model.c_str(), cam_hfov);
    int out_w = small ? SMALL_W : CAM_W;    // размер кадра, который получает алгоритм
    int out_h = small ? SMALL_H : CAM_H;
    const double focal = out_w / (2.0*tan(cam_hfov*M_PI/360.0));
    const std::string &lens = camera_model == "imx290" ? lens_imx290 : lens_imx462;
    if (phase_ortho) {
        if (camera_model!="imx290" || lens=="0" || !mav_tilt || !mav_yaw ||
            engine_option("phase-ortho-profile",lens.c_str())!=1) {
            fprintf(stderr,"vo: phase-ortho requires IMX290 calibration, mav-tilt and mav-yaw\n");
            return 1;
        }
        fprintf(stderr,"vo: phase-ortho on (IMX290, common height per pair)\n");
    } else if (phase_undistort) {
        if (engine_option("phase-rectify-profile",lens.c_str())!=1) {
            fprintf(stderr,"vo: invalid phase lens profile for %s\n",camera_model.c_str());
            return 1;
        }
        fprintf(stderr,"vo: phase undistort %s (%s)\n",
                lens=="0" ? "off: no profile" : "on",camera_model.c_str());
    }
    tracker_set_focal(focal);
    // Во всех трёх режимах одинаково учитываем высоту, гироскоп и краткие потери опоры.
    const auto height_mode = range_uses_grf500("/dev/ttyS3") ? MetricTrack::GRF_ABSOLUTE :
                             mav_odometry ? MetricTrack::VERIFIED : MetricTrack::LEGACY_JC02;
    if (height_mode == MetricTrack::GRF_ABSOLUTE)
        fprintf(stderr,"vo: GRF-500 absolute scale, no ground zero\n");
    MetricTrack metric(focal, false, true, !strcmp(engine_name(),"klt") ? MetricTrack::KLT :
                       !strcmp(engine_name(),"ccorr") ? MetricTrack::ZNCC : MetricTrack::PHASE,
                       height_mode);
    const MetricResult &tk = metric.result();
    // Запрашиваем SCALED_IMU и при работе без записи. Журнал открывается только с -rec.
    PhaseHeading heading{};
    OdometryHeading odom_heading{};
    GroundDelta ground_delta{};
    if (mav_odometry==2) setenv("VO_BODY_DELTA","1",1);
    else unsetenv("VO_BODY_DELTA");
    if (mav_odometry) {
        setenv("VO_ODOMETRY_EKF","1",1);
        if (mav_odometry==2)
            fprintf(stderr,"vo: VISION_POSITION_DELTA 11011 body FRD, EKF attitude + laser + barometer or confirmed standstill\n");
        else fprintf(stderr,"vo: ODOMETRY waiting for EKF attitude and stable yaw\n");
    } else unsetenv("VO_ODOMETRY_EKF");
    const bool use_gyro = phase_ortho && mav_yaw && mav_tilt;
    const bool adaptive_phase = use_gyro && !strcmp(engine_name(), "phase");
    if (adaptive_phase)
        fprintf(stderr, "vo: phase adaptive heading (gyro + ATTITUDE), XY window 480 ms\n");
    if (use_gyro)
        setenv("VO_RECORD_IMU","1",1);
    else
        unsetenv("VO_RECORD_IMU");
    tracker_params()->imu_axes=ImuAxes::BodyFRD;
    FILE *status_log = stdout;
    FILE *rec_video = NULL;
    if (!rec_dir.empty()) {
        // Запись полёта — сырой полный кадр из DMA-буфера; с -s кодер занят отладочным видео.
        if (stream || small || use_cpu) {
            fprintf(stderr, "vo: -rec works only without -s, -small, -cpu\n");
            return 1;
        }
        std::string vpath = rec_dir + "/video.h265", cpath = rec_dir + "/frames.csv";
        // Очередь и дочерние службы используют одно подтверждение записи.
        if (setenv("VO_RECORD_GROUP_SYNC", "1", 1)) { perror("record environment"); return 1; }
        if (record_start_mode(rec_dir.c_str(), rec_batch_ms, rec_sync_ms) < 0) { perror("record writer"); return 1; }
        if (rec_binary && record_binary_start()) { perror("flight.bin"); return 1; }
        rec_video = record_open(vpath.c_str(), "wb");
        rec_csv = record_open(cpath.c_str(), "w");
#ifdef VO_PHASE_TRACE
        if (!phase_trace_open(rec_dir.c_str())) return 1;
#endif
        rec_index=record_open((rec_dir+"/video_index.csv").c_str(),"w");
        h265enc_set_index(rec_index);
        if (!rec_video || !rec_csv || !rec_index || record_bind_video(rec_video, rec_index)) {
            fprintf(stderr, "vo: cannot write to %s: %s\n", rec_dir.c_str(), strerror(errno));
            return 1;
        }
        fprintf(rec_csv, "frame,t,rec,mode,x,y,psi_deg,points,tracked,inliers,cells,refs,ref_why,noise,feig,fdw,ms_prep,ms_vo,"
                         "roll_deg,pitch_deg,yaw_deg,alt_rel_m,mav_age_ms,algorithm,phase_response,phase_overlap,phase_crop,phase_psr,phase_ms,initialized,no_height,capture_ns,fc_boot_s,sync_valid,sync_offset_s,sync_rtt_s,sync_epoch,att_boot_ms,pos_boot_ms,att_receive_t,pos_receive_t,att_alignment,pos_alignment,att_used_boot_s,pos_used_boot_s,phase_min_response,result_age_ms,gyro_rotation_rad\n");
        // На ПК этот канал восстанавливается как track.csv для карты маршрута.
        track_csv = record_open((rec_dir + "/track.csv").c_str(), "w");
        if (track_csv) {
            LOG_ROW(track_csv,TrackInfo,
                    cam_hfov, track_h0, small ? SMALL_W : CAM_W);
            fprintf(track_csv, "t,mode,x_m,y_m,dist_m,h_m,h_src,frame,laser_interval_m,fc_interval_m,reason,laser_session,laser_seq,recent_laser_m,frame_fc_m,laser_vertical_m,laser_zero_m,fusion,optical_x_m,optical_y_m,optical_dist_m\n");
        }
        // Снимки трекера (точки и состояние) — для отладочного видео, которое потом собирает ПК.
        if (rec_points && snaplog_open((rec_dir + "/points.bin").c_str(), out_w, out_h) < 0)
            fprintf(stderr, "vo: cannot write points.bin, going on without it\n");
        stream_out = rec_video;             // поток кодера пишет в файл, а не в stdout
        dbg_kbps = rec_kbps;
    }

    if (stream) {
        if (isatty(STDOUT_FILENO)) {
            fprintf(stderr, "vo -s: stdout is a terminal, run it via scripts/stream.sh\n");
            return 1;
        }
        // stdout занят видео. Копию настоящего stdout (dup) оставляем для видео, а дескриптор 1
        // направляем в stderr (dup2): теперь все printf — и наши, и библиотек — идут в stderr.
        int flags = fcntl(STDOUT_FILENO, F_GETFL);
        if (flags < 0 || fcntl(STDOUT_FILENO, F_SETFL, flags | O_NONBLOCK) < 0) {
            perror("vo: configure preview output");
            return 1;
        }
        stream_out = fdopen(dup(STDOUT_FILENO), "wb");
        if (!stream_out || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
            perror("vo: redirect preview output");
            return 1;
        }
    }
    printf("vo: OpenCV %s, frame %dx%d, prep on %s, %s tracker, debug video %s%s%s\n", CV_VERSION,
           out_w, out_h, use_cpu ? "CPU" : "RGA", engine_name(),
           stream ? "on" : "off", rec_dir.empty() ? "" : ", recording to ", rec_dir.c_str());
    int encode = stream || !rec_dir.empty();    // кодер нужен: отладочное видео или запись полёта

    if (rec_csv && !(status_log = record_status_stream())) {
        perror("record status log");
        return 1;
    }
    if (rec_csv && (rec_binary || rec_sensors) && record_links_start(rec_dir.c_str())) {
        perror("record sensor channels");
        return 1;
    }
    const bool mav_on = session.start_sensors("/dev/ttyS3", RANGE_SOCKET,
                                              mav_dev.c_str(), mav_baud, mav_roll_sign, mav_pitch_sign);
    if (mav_on && mav_yaw) {
        printf("vo: yaw from flight controller (sign %+d)\n",mav_yaw_sign);
    }

    if (RK_MPI_SYS_Init() != RK_SUCCESS) { fprintf(stderr, "RK_MPI_SYS_Init failed\n"); return 1; }

    const bool auto_exposure = camera_model == "imx290";
    const bool buffered_phase = rec_csv && auto_exposure;
    int stride = camera_open(buffered_phase);
    // При включении питания камера сбрасывает режим. Установить фильтр до обработки первого кадра.
    if (stride >= 0 && camera_model == "imx462" && ir_cut >= 0 && camera_set_mono(!ir_cut) < 0)
        fprintf(stderr, "vo: cannot set IR-cut filter to %d; camera mode unknown\n", ir_cut);
    if (stride < 0 || (!use_cpu && rga_prep_open(CAM_W, CAM_H, stride/2, out_w, out_h) != 0) ||
        !engine_open({out_w, out_h}, use_cpu) ||
        (encode && h265enc_open(CAM_W, CAM_H, dbg_kbps, buffered_phase) < 0)) {
        fprintf(stderr,"vo: camera, DMA buffer or video encoder initialization failed\n");
        h265enc_close();
        engine_close();
        rga_prep_close();
        camera_close();
        RK_MPI_SYS_Exit();
        return 1;
    }

    pthread_t th, th_draw;
    const bool encoder_started = encode && pthread_create(&th, NULL, stream_thread, NULL) == 0;    // сжатие и отправка/запись видео
    const bool draw_started = stream && encoder_started && pthread_create(&th_draw, NULL, draw_thread, NULL) == 0; // рисование пометок (только -s)

    bool failed = (encode && !encoder_started) || (stream && !draw_started);
    if (failed) { fprintf(stderr, "vo: cannot start video threads\n"); running = false; }

    pthread_t capture;
    bool capture_started = false;
    bool prepared = false;
#ifdef VO_PHASE_TRACE
    pthread_t prep_thread;
    if (buffered_phase && !failed) {
        prepared = RK_MPI_MMZ_Alloc(&prep_input, CAM_W*((CAM_H+15)&~15)*3/2,
                                    RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE) == 0;
        if (!prepared) { fprintf(stderr, "vo: cannot allocate phase prep buffer\n"); failed=true; running=false; }
    }
#endif
    if (rec_csv && !failed) {
        const int wanted = buffered_phase ? int(sizeof(captures) / sizeof(captures[0])) : 1;
        while (capture_capacity < wanted && RK_MPI_MMZ_Alloc(&captures[capture_capacity].gray,
               CAM_W*((CAM_H+15)&~15)*3/2, prepared ? RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE : RK_MMZ_ALLOC_TYPE_CMA) == 0) ++capture_capacity;
        capture_started = capture_capacity > 0 && pthread_create(&capture, nullptr, capture_thread, nullptr) == 0;
        if (!capture_started) { fprintf(stderr, "vo: cannot start capture\n"); running=false; failed=true; }
    }
#ifdef VO_PHASE_TRACE
    bool prep_started = prepared && capture_started && pthread_create(&prep_thread, nullptr, prepare_phase, nullptr) == 0;
    if (prepared && !prep_started) { fprintf(stderr, "vo: cannot start phase prep\n"); failed=true; running=false; }
    PhaseExposure item{};
#endif
    int processed = 0;
    int ok_frames = 0;
    bool received_mav = false;
    double first_capture = 0, last_capture = 0;
    cv::Mat y_full(CAM_H, CAM_W, CV_8UC1);  // яркость полного кадра 1920×1080 (только для -cpu)
    cv::Mat cpu_gray(out_h, out_w, CV_8UC1);// кадр алгоритма в режиме -cpu

    int    frame = 0, frames_in_sec = 0;    // всего кадров / кадров за текущую секунду
    double t_last = now_sec();              // начало текущей секунды
    double t_work = 0, t_vo = 0;           // суммарное время подготовки / фазы за секунду
    double fps = 0;                         // последний измеренный fps (для подписи на картинке)
    double ms[2] = { 0, 0 };                // последние средние времена подготовки и фазы, мс

    while (!failed && (running || capture_started)) {
        // 1. Захват: ждём кадр. Пока буфер у нас, камера пишет в другие буферы.
        int idx = -1, recorded = 0;
        double t_frame = 0;
        if (!capture_started) {
            idx = camera_wait(250);
            if (idx < 0 && (errno == EAGAIN || errno == EINTR)) continue;
            if (idx < 0) {
                if (running) { perror("camera_wait"); failed = true; }
                break;
            }
            t_frame = camera_time(idx);
        }
        double t0 = now_sec();
        cv::Mat gray;
        double prep_ms = 0;
        ExposureStatus exposure{};
#ifdef VO_PHASE_TRACE
        if (prepared) {
            std::unique_lock<std::mutex> lock(phase_mutex);
            phase_ready.wait(lock, []{ return phase_count || prepare_done; });
            if (!phase_count) break;
            std::swap(item, ready_phase[phase_first]);
            phase_first = (phase_first + 1) % phase_capacity;
            --phase_count;
            frame = item.frame;
            recorded = item.recorded;
            t_frame = item.time;
            prep_ms = item.prep_ms;
            exposure = item.exposure;
        } else
#endif
        {
            int gray_fd = use_cpu ? -1 : engine_next_fd();
            if (!use_cpu) {
                if (capture_started) {
                    std::unique_lock<std::mutex> lock(capture_mutex);
                    capture_ready.wait(lock, [&]{ return capture_count || capture_done; });
                    if (!capture_count) break;
                    const CaptureFrame &slot = captures[capture_first];
                    t0 = now_sec();
                    frame = slot.frame;
                    t_frame = slot.time;
                    recorded = slot.recorded;
                    if (rga_scale_gray(RK_MPI_MB_Handle2Fd(slot.gray), CAM_W, CAM_H,
                                       gray_fd, out_w, out_h) < 0) { failed = true; break; }
                    capture_first = (capture_first + 1) % capture_capacity;
                    --capture_count;
                } else {
                    int ok = rga_prep_run(camera_fd(idx), gray_fd) == 0;
                    if ((!stream && camera_put(idx) < 0) || !ok) { failed = true; break; }
                }
                gray = engine_gray();
                if (gray.empty()) { fprintf(stderr,"vo: unavailable gray frame\n"); failed=true; break; }
            } else {
                // Процессор. UYVY: на 2 пикселя 4 байта U Y0 V Y1. Если смотреть на кадр как на
                // 2-канальную картинку, яркость Y — это канал 1. cv::Mat здесь не копирует данные,
                // а «смотрит» прямо на буфер камеры.
                cv::Mat uyvy(CAM_H, CAM_W, CV_8UC2, (void *)camera_ptr(idx), stride);
                cv::extractChannel(uyvy, y_full, 1);
                if (!stream && camera_put(idx) < 0) { failed = true; break; }
                if (small)      // INTER_AREA усредняет пиксели — лучший способ уменьшения без «лесенки»
                    cv::resize(y_full, cpu_gray, cpu_gray.size(), 0, 0, cv::INTER_AREA);
                else
                    y_full.copyTo(cpu_gray);
                gray = cpu_gray;
            }
            if (auto_exposure) imx290_ae_update(gray.data, gray.cols, gray.rows, gray.step, t_frame);
            engine_prepare(gray_fd, gray);
            prep_ms = (now_sec()-t0)*1000;
        }
        t_work += prep_ms*0.001;

        // 3. Алгоритм: измерение сдвига и накопление пути.
#ifdef VO_PHASE_TRACE
        phase_trace_frame(frame);
#endif
        double t1 = now_sec();
        ImuSample imu = {};
        MavState frame_mav={};
        M01History laser{};
        double sample_time;
#ifdef VO_PHASE_TRACE
        if (prepared) {
            frame_mav = item.mav;
            laser = item.laser;
            sample_time = item.sampled;
        } else
#endif
        {
            if (mav_on) fc_frame(&frame_mav,t_frame);
            m01_frame_history(t_frame, &laser);
            sample_time = now_sec();
        }
        if (mav_on) {
            const MavState &s=frame_mav;
            double now=sample_time;
            if ((mav_yaw || mav_tilt) && s.t_att>0 && (s.sync_valid || (now-s.t_att>=0 && now-s.t_att<0.2))) {
                // Знаки крена/тангажа уже применены при приёме MAVLink.
                double yaw=unwrap_yaw(s.yaw);
                imu={1,mav_tilt?s.roll:0,mav_tilt?s.pitch:0,mav_yaw?mav_yaw_sign*yaw:0,s.sync_epoch};
            }
        }
        const double fc_height = metric_fc_height(t_frame,frame_mav.t_pos,
            frame_mav.sync_valid && (frame_mav.pos_alignment==1 || frame_mav.pos_alignment==2),
            frame_mav.alt_rel,track_h0);
        const int prev_refs = tracker_state()->refs;
#ifdef VO_PHASE_TRACE
        phase_profile() = prepared ? item.profile : PhaseProfile{};
        if (prepared) phase_update_prepared(item.small, {out_w,out_h}, t_frame, imu.valid?&imu:nullptr, item.spot, item.patch);
        else
#endif
            engine_update(gray,t_frame,imu.valid?&imu:NULL,m01_spot(gray));
#ifdef VO_PHASE_TRACE
        const double heading_begin = phase_clock();
#endif
        double rotation = 0;
        if (use_gyro) {
            // Часы измерения SCALED_IMU и экспозиция должны относиться к одной эпохе ФК.
            const double boot = t_frame + frame_mav.sync_offset;
            const bool aligned = imu.valid && frame_mav.sync_valid && boot > 0.1 && boot < 4294967.;
            FcImuSample raw[32];
            PhaseGyro samples[32];
            int n = 0;
            if (aligned) {
                const uint32_t end = (uint32_t)(boot*1000.);
                // Перекрытие учитывает запоздавшие пакеты. Повторные метки отфильтрует интегратор.
                const double from = std::isfinite(heading.t) ? std::fmin(heading.t,boot-0.08) : boot-0.08;
                const uint32_t begin = (uint32_t)(1000.*std::fmax(0.,std::fmax(boot-0.2,from)));
                n = fc_imu_window(frame_mav.sync_epoch,begin,end,raw,32);
                for (int j=0; j<n; ++j)
                    samples[j] = {raw[j].ms*0.001, raw[j].gyro[1], raw[j].gyro[2]};
            }
            rotation = mav_yaw_sign * phase_heading_update(heading,boot,frame_mav.sync_epoch,
                frame_mav.roll,frame_mav.pitch,aligned ? frame_mav.yaw : NAN,samples,n,
                tracker_params()->gyro_bias_y, tracker_params()->gyro_bias_z, fc_height, adaptive_phase);
        }
#ifdef VO_PHASE_TRACE
        phase_profile().heading = phase_clock()-heading_begin;
#endif
        const double result_age_ms = (now_sec() - t_frame)*1000;
        t_vo += now_sec() - t1;
        const TrackerState *state = tracker_state();
        // Без TIMESYNC углы относятся ко времени их приёма, которое может быть позже экспозиции.
        const bool has_tilt = frame_mav.t_att > 0;
        const double tilt_t = frame_mav.sync_valid ? t_frame : frame_mav.t_att;
        const double down = has_tilt ? metric_beam_down(frame_mav.roll,frame_mav.pitch) : NAN;
#ifdef VO_PHASE_TRACE
        const double metric_begin = phase_clock();
#endif
        odom_ready=false;
        const bool was_aligned=std::isfinite(odom_heading.offset);
        MetricPose pose{};
        if (mav_odometry==1 && imu.valid)
            pose=odometry_pose(odom_heading,frame_mav,t_frame,state->psi,rotation);
        if (mav_odometry==2 && imu.valid)
            pose=body_pose(frame_mav,t_frame,state->psi-rotation,state->phase.response);
        if (was_aligned!=std::isfinite(odom_heading.offset))
            fprintf(stderr,"vo: ODOMETRY frame %d epoch %u yaw %.2f deg offset %.2f deg\n",
                    frame,odom_heading.epoch,frame_mav.yaw*180/M_PI,odom_heading.offset*180/M_PI);
        const MetricFrame observation{frame,state->mode,t_frame,state->X,state->Y,fc_height,frame_mav.sync_epoch,
                       state->mode != TM_LOST && !state->no_height, !!state->initialized,has_tilt ? tilt_t : t_frame,down,pose,rotation,
                       use_gyro && imu.valid ? frame_mav.roll : NAN, frame_mav.pitch, state->psi,
                       adaptive_phase ? phase_noise_weight(heading.rate_energy,fc_height) : NAN};
        metric.update(observation,laser,write_metric);
        // Лазер иногда закрывает сразу несколько шагов. Не создаём очередь старых поз.
        if (odom_ready && pose.valid && state->mode==TM_OK && !state->no_height && !state->initialized)
            fc_send_odometry(odom_packet);
        if (mav_odometry==2) {
            VisionDeltaPacket delta{};
            if (body_delta_frame(body_delta,ground_delta,observation,frame_mav,delta) && !fc_send_delta(delta))
                body_delta={};
        }
#ifdef VO_PHASE_TRACE
        phase_profile().metric = phase_clock()-metric_begin;
        phase_report(frame);
#endif
        // 4. Отладочное видео (не ждёт кодер).
        if (stream) {
            send_debug_frame(idx, stride, out_w, use_cpu, frame, fps, ms);
            if (camera_put(idx) < 0) { failed = true; break; }
        }

        // Журналы VO относятся к тому кадру, который забрали из потока захвата.
        if (rec_csv) {
            const TrackerState *tr = tracker_state();
            static const char *mn[] = { "OK", "PRED", "LOST" };
            // Углы и высота контроллера на момент кадра (и насколько они свежие) — пусто, если их нет.
            if (frame_mav.n_msgs) received_mav = true;
            if (!processed) first_capture = t_frame;
            last_capture = t_frame;
            if (tr->mode == TM_OK) ++ok_frames;
            LOG_ROW(rec_csv,Frame,
                    frame, t_frame, recorded, mn[tr->mode], tr->X, tr->Y, tr->psi * 180 / 3.14159265,
                    tr->points, tr->tracked, tr->m.inliers, tr->cells, tr->refs,
                    (tr->ref_age == 0 || tr->refs != prev_refs) && tr->ref_why ? tr->ref_why : "-", tr->noise, tr->feig, tr->fdw,
                    prep_ms, (now_sec() - t1) * 1000);
            if (mav_on && frame_mav.t_att > 0) {
                const MavState &s=frame_mav;
                LOG_ROW(rec_csv,Attitude,s.roll * 57.29578f,s.pitch * 57.29578f,s.yaw * 57.29578f);
                if (s.t_pos > 0) LOG_ROW(rec_csv,Altitude,s.alt_rel);
                LOG_ROW(rec_csv,Age,(now_sec() - s.t_att) * 1000);
            } else fputs(",,,,",rec_csv);
            LOG_ROW(rec_csv,FrameEnd,engine_name(),
                    tr->phase.response,tr->phase.overlap,tr->phase.crop,tr->phase.psr,tr->phase.ms,
                    tr->initialized,tr->no_height,(unsigned long long)llround(t_frame*1e9),
                    frame_mav.sync_valid?t_frame+frame_mav.sync_offset:NAN,frame_mav.sync_valid,
                    frame_mav.sync_offset,frame_mav.sync_rtt,frame_mav.sync_epoch,
                    frame_mav.att_boot_ms,frame_mav.pos_boot_ms,frame_mav.t_att,frame_mav.t_pos,
                    frame_mav.att_alignment,frame_mav.pos_alignment,frame_mav.att_used_boot_s,frame_mav.pos_used_boot_s,tr->phase_min_response,result_age_ms,rotation);
            // Снимок трекера для отладочного видео (ПК нарисует его поверх сырого видео тем же кодом, что в вебе).
            SnapExtra ex;
            ex.fps = (float)fps;
            ex.ms_prep = (float)prep_ms;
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
        ++processed;
        frames_in_sec++;
        double t = now_sec();
        if (t - t_last >= 1.0) {
            const TrackerState *ts = tracker_state();
            fps = frames_in_sec / (t - t_last);
            ms[0] = t_work * 1000 / frames_in_sec;
            ms[1] = t_vo * 1000 / frames_in_sec;
            static const char *mode_name[] = { "OK", "PRED", "LOST" };
            LOG_ROW(status_log,Status,
                   frame, fps, ms[0], ms[1], ts->ms_klt, ts->ms_ransac, ts->ms_fill, ts->ms_fill_bg,
                   ts->points, ts->tracked, ts->m.inliers, ts->added, ts->feig, ts->fdw, ts->noise, mode_name[ts->mode],
                   ts->X, ts->Y, ts->psi * 180 / 3.14159265, ts->frames_pred, ts->frames_lost,
                   ts->refs, ts->ref_age, ts->ref_why ? ts->ref_why : "-");
            if (auto_exposure) imx290_ae_report(status_log, prepared ? exposure : imx290_ae_snapshot());
            if (mav_on) {       // контроллер: углы, высота, сколько пакетов (видно, жива ли связь)
                MavState s;
                fc_latest(&s);
                LOG_ROW(status_log,StatusMav,s.n_msgs, s.n_crc_err, s.n_att, s.roll * 57.29578f, s.pitch * 57.29578f,
                       s.yaw * 57.29578f, s.alt_rel, s.fix, s.sats);
            }
            LOG_ROW(status_log,StatusTrack,
                   tk.x, tk.y, sqrt(tk.x * tk.x + tk.y * tk.y), tk.dist, tk.h, tk.src);
            fflush(status_log);
            if (rec_csv) {      // Передаём последние строки из stdio в очередь писателя.
#ifdef VO_PHASE_TRACE
                if (!phase_trace_flush()) { perror("phase_attempts.csv"); failed=true; running=false; }
#endif
                fflush(rec_csv);
                if (record_error()) { failed = true; running = false; }
            }
            if (track_csv) {
                fflush(track_csv);
            }
            snaplog_sync();     // points.bin — тоже раз в секунду
            frames_in_sec = 0;
            t_work = 0;
            t_vo = 0;
            t_last = t;
        }
    }

    // Остановка: будим поток видео, ждём его завершения и только потом закрываем кодер.
    running = 0;
    if (capture_started) {
        pthread_join(capture, nullptr);
        failed |= capture_failed;
    }
#ifdef VO_PHASE_TRACE
    if (prep_started) {
        pthread_join(prep_thread, nullptr);
        failed |= prepare_failed;
    }
    if (prep_input) RK_MPI_MMZ_Free(prep_input);
#endif
    for (int i = 0; i < capture_capacity; ++i) RK_MPI_MMZ_Free(captures[i].gray);
    if (draw_started) {
        pthread_mutex_lock(&dbg_mtx);
        pthread_cond_signal(&dbg_cv);       // разбудить поток рисования — он увидит running = 0
        pthread_mutex_unlock(&dbg_mtx);
        pthread_join(th_draw, NULL);
    }
    if (encode) {
        h265enc_stop();
        if (encoder_started) pthread_join(th, NULL);
        h265enc_close();
    }
    if (rec_index) { fclose(rec_index); }
#ifdef VO_PHASE_TRACE
    if (!phase_trace_close()) { perror("phase_attempts.csv"); failed=true; }
#endif
    if (rec_csv) { fclose(rec_csv); }
    metric.finish(write_metric);
    if (track_csv) { fclose(track_csv); }
    imx290_ae_close();
    snaplog_close();
    if (rec_video) { fclose(rec_video); }
    engine_close();
    rga_prep_close();
    camera_close();
    RK_MPI_SYS_Exit();
    session.stop_sensors();
    if (record_finish() < 0) { perror("recording"); failed = true; }
    // Краткая сводка для списка полётов до распаковки на ПК.
    if (rec_binary && !rec_dir.empty() && !failed && !output_failed)
        printf("flight_summary=%d %d %.3f %.3f %.3f %.3f %.5f %d\n", processed, ok_frames,
               last_capture - first_capture, tk.x, tk.y, tk.dist, cam_hfov, received_mav);
    printf("vo: processed %d VO frames\n", processed);
    return failed || output_failed ? 1 : 0;
}
