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
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <ctype.h>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "rk_mpi_sys.h"
#include "camera.h"
#include "h264enc.h"
#include "overlay.h"
#include "tracker.h"
#include "rga_prep.h"
#include "rve_lk.h"
#include "feature_grid.h"

#define SMALL_W  320    ///< ширина кадра алгоритма с ключом -small (1920 / 6)
#define SMALL_H  180    ///< высота кадра алгоритма с ключом -small (1080 / 6)
#define DBG_W    960    ///< ширина отладочного видео (кадр алгоритма уменьшается RGA; при -small — увеличивается)
#define DBG_H    540    ///< высота отладочного видео
#define TEXT_LINES 6    ///< строк текста на отладочном видео
#define TEXT_EVERY 6    ///< перерисовывать текст раз в столько кадров (5 раз в секунду)

static volatile int running = 1;    ///< 1 — работаем, 0 — пора выходить
static FILE        *stream_out = NULL;  ///< настоящий stdout — сюда идёт видео (ключ -s)
static int          dbg_kbps = 8000;    ///< битрейт отладочного видео, кбит/с (ключ -dbg-kbps)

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
    while (running) {
        int r = h264enc_run_once(stream_out);
        if (r == 1) break;              // h264enc_stop(): программа завершается
        if (r < 0) {
            fprintf(stderr, "stream: write failed, stopping\n");
            running = 0;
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
        if      (k == "fq")    fp->quality = (float)atof(v);
        else if (k == "fcq")   fp->cell_quality = (float)atof(v);
        else if (k == "feig")  fp->min_eig = (float)atof(v);
        else if (k == "fdw")   fp->detect_w = atoi(v);
        else if (k == "fedge") fp->edge_ratio = (float)atof(v);
        else if (k == "rotmax" || k == "rot-max")       tp->rot_max_deg = (float)atof(v);
        else if (k == "minkeep" || k == "min-keep")     tp->min_keep = atoi(v);
        else if (k == "shiftfrac" || k == "shift-frac") tp->shift_frac = (float)atof(v);
        else if (k == "dbg-kbps")  dbg_kbps = atoi(v);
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
    int dbg_w = DBG_W, dbg_h = DBG_H;       // размер отладочного видео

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
    printf("vo: OpenCV %s, frame %dx%d, prep on %s, KLT on %s, debug video %s\n", CV_VERSION,
           out_w, out_h, use_cpu ? "CPU" : "RGA", use_cpu ? "CPU" : "RVE",
           stream ? "on" : "off");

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
        (stream && h264enc_open(dbg_w, dbg_h, dbg_kbps) < 0)) {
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
    if (stream) {
        pthread_create(&th, NULL, stream_thread, NULL);     // сжатие и отправка видео
        pthread_create(&th_draw, NULL, draw_thread, NULL);  // рисование пометок
    }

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
        double t1 = now_sec();
        tracker_update(gray, gray_slot, t_frame);
        t_klt += now_sec() - t1;

        // 4. Отладочное видео (не ждёт кодер).
        if (stream)
            send_debug_frame(gray, gray_slot >= 0 ? rve_lk_slot_fd(lk, gray_slot) : -1, frame, fps, ms);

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
                   "pts %d klt %d inl %d new %d feig %.2g fdw %d %s | path X %+.1f Y %+.1f psi %+.2f deg | pred %d lost %d | ref #%d age %d %s\n",
                   frame, fps, ms[0], ms[1], ts->ms_klt, ts->ms_ransac, ts->ms_fill, ts->ms_fill_bg,
                   ts->points, ts->tracked, ts->m.inliers, ts->added, ts->feig, ts->fdw, mode_name[ts->mode],
                   ts->X, ts->Y, ts->psi * 180 / 3.14159265, ts->frames_pred, ts->frames_lost,
                   ts->refs, ts->ref_age, ts->ref_why ? ts->ref_why : "-");
            fflush(stdout);     // сразу вывести строку (по ssh вывод иначе копится в буфере)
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
        h264enc_stop();
        pthread_join(th, NULL);
        h264enc_close();
    }
    rve_lk_close(lk_small);
    rve_lk_close(lk);
    rga_prep_close();
    camera_close();
    RK_MPI_SYS_Exit();
    printf("vo: stopped after %d frames\n", frame);
    return 0;
}
