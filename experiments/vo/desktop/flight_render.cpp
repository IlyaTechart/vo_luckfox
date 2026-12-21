/**
 * @file flight_render.cpp
 * @brief Отладочное видео полёта «как в вебе» из записи платы: сырое видео + снимки трекера (points.bin).
 *
 * Плата в полёте пишет сырое видео (video.h265, в прежних записях video.h264) и на каждый кадр — снимок трекера (points.bin, src/vo/snaplog.h):
 * точки, состояние, метры трекера, крен/тангаж/высоту контроллера. Эта программа на ПК накладывает снимки на видео
 * ТЕМ ЖЕ кодом рисования, что у платы в отладочном видео (tracker_draw, tracker_text, overlay в NV12), и сжимает
 * результат в H.264 (ffmpeg, libx264) — `video_debug.mp4` играет в браузере и в любом плеере.
 *
 * Что видно: сетка, точки (зелёные — согласные, красные — найдены, но несогласны, белые — не найдены), их хвосты
 * (жёлтые; собираются по номеру точки — в файл хвосты не пишутся), сверху — полоса текста как в вебе и строка
 * трекера в метрах и контроллера.
 *
 * Индекс кодера задаёт порядок видео. Снимки сопоставляются по номеру и времени захвата.
 * Для старых записей без индекса используется флаг rec.
 *
 * Запуск: ./desktop/build/flight_render ПАПКА_ПОЛЁТА [--out файл.mp4] [--w 960]
 *   ПАПКА_ПОЛЁТА — с видео камеры и points.bin (например video/flights/027_1112_0941); по умолчанию
 *   результат — ПАПКА/video_debug.mp4, ширина 960 (как отладочное видео в вебе).
 * Ход печатается строками «render: N %» (их показывает веб-интерфейс).
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include <fstream>
#include <map>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "tracker.h"
#include "overlay.h"
#include "snaplog.h"
#include "flight_mux.h"
#include <unistd.h>

#define TRAIL_LEN  30       ///< длина хвоста точки, кадров — как TRAIL_LEN в tracker.cpp (1 секунда)
#define TEXT_LINES 7        ///< строк текста: 6 как в вебе + строка трекера в метрах и контроллера

/**
 * @brief Размер файла, байт (для хода работы в процентах).
 */
static long file_size(const char *path)
{
    struct stat st;
    return stat(path, &st) == 0 ? (long)st.st_size : 0;
}

/**
 * @brief Полоса текста сверху (как render_text в vo_main.cpp) + строка метров и контроллера.
 * @param band_y, band_uv плоскости полосы (создаются здесь)
 * @param w   ширина видео
 * @param f   кадр журнала (номер, тайминги, метры, контроллер)
 * @param t0  время первого кадра, с (для «времени полёта»)
 */
static void render_band(cv::Mat &band_y, cv::Mat &band_uv, int w, const SnapFrame &f, double t0)
{
    Overlay t;
    int step = ov_line_height(w);
    int h = (step * TEXT_LINES + 4 + 1) & ~1;       // чётная: у UV высота вдвое меньше
    band_y.create(h, w, CV_8UC1);
    band_uv.create(h / 2, w / 2, CV_8UC2);
    band_y.setTo(cv::Scalar(16));                   // тёмный фон полосы
    band_uv.setTo(cv::Scalar(128, 128));
    t.y = band_y;
    t.uv = band_uv;
    t.scale = 1;

    char text[160];
    snprintf(text, sizeof(text), "frame %d  %.1f fps  prep %.1f ms  vo %.1f ms", f.frame, f.ex.fps, f.ex.ms_prep,
             f.ex.ms_vo);
    ov_text(t, 0, text, OV_GREEN);
    tracker_text(t, 1);
    // Последняя строка — то, чего нет в отладочном видео платы: время, метры трекера, контроллер.
    double ts = f.t - t0;
    char mav[80] = "mav -";
    if (!std::isnan(f.ex.roll))
        snprintf(mav, sizeof(mav), "roll %+.1f pitch %+.1f alt %s m", f.ex.roll, f.ex.pitch,
                 std::isnan(f.ex.alt_rel) ? "-" : cv::format("%.1f", f.ex.alt_rel).c_str());
    snprintf(text, sizeof(text), "t %d:%02d  track X %+.1f Y %+.1f m  path %.1f m  H %.1f m | %s",
             (int)(ts / 60), (int)ts % 60, f.ex.tk_x, f.ex.tk_y, f.ex.tk_dist, f.ex.tk_h, mav);
    ov_text(t, TEXT_LINES - 1, text, OV_YELLOW);
}

/**
 * @brief Читает соответствие кадров до конца индекса или нулевого хвоста после последней строки.
 * @param[in] path Путь к индексу рядом с исходным видео.
 * @param[out] frames Номера кадров журнала в порядке кодирования.
 * @param[out] independent Раздельные захват и VO, допустимы видеокадры без снимка.
 * @param[out] times Время каждого кадра камеры в микросекундах.
 * @param[out] indexed Признак записи с отдельным индексом.
 * @return true для корректного индекса и старых записей без индекса.
 */
static bool read_video_index(const std::string &path, std::vector<int> &frames, bool &indexed, bool &independent, std::vector<int64_t> &times)
{
    std::ifstream index(path, std::ios::binary);
    indexed = index.is_open();
    if (!indexed) return errno == ENOENT;
    std::string line;
    if (!std::getline(index, line)) return false;
    independent = line.find(",camera_sequence") != std::string::npos;
    while (std::getline(index, line)) {
        if (!line.empty() && line.front() == '\0') {
            // При обрыве записи после последней полной строки может остаться нулевой хвост.
            if (!index.eof() || line.find_first_not_of('\0') != std::string::npos) return false;
            break;
        }
        int number, frame_id;
        long long capture_ns;
        if (line.find('\0') != std::string::npos ||
            sscanf(line.c_str(), "%d,%d,%lld", &number, &frame_id, &capture_ns) != 3 ||
            number != (int)frames.size() || frame_id < 0 ||
            (!frames.empty() && frame_id <= frames.back())) return false;
        if (capture_ns <= 0 || (!times.empty() && (capture_ns+500)/1000 <= times.back())) return false;
        times.push_back((capture_ns+500)/1000);
        frames.push_back(frame_id);
    }
    return !index.bad() && !frames.empty();
}

/**
 * @brief Точка входа: разбор ключей, два ffmpeg (чтение сырого видео, запись отладочного), цикл по журналу.
 */
int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: flight_render FLIGHT_DIR [--camera-only | --out file.mp4 --w 960]\n");
        return 1;
    }
    std::string dir = argv[1], out = dir + "/video_debug.mp4";
    int W = 960;
    for (int i = 2; i + 1 < argc; i++) {
        if (!strcmp(argv[i], "--out")) out = argv[++i];
        else if (!strcmp(argv[i], "--w")) W = atoi(argv[++i]) & ~1;
    }
    std::string vpath = dir + "/video.h265", ppath = dir + "/points.bin";
    struct stat st;
    if (stat(vpath.c_str(), &st) < 0 && errno == ENOENT) vpath = dir + "/video.h264";
    std::vector<int> confirmed;
    std::vector<int64_t> times;
    bool indexed = false, independent = false;
    if (!read_video_index(dir + "/video_index.csv", confirmed, indexed, independent, times)) {
        fprintf(stderr, "flight_render: invalid video_index.csv\n");
        return 1;
    }

    if (argc==3 && !strcmp(argv[2],"--camera-only"))
        return flight_mux(vpath, dir+"/video.mp4", times) ? 0 : 1;
    int fw = 0, fh = 0;
    FILE *pf = snaplog_read_open(ppath.c_str(), fw, fh);
    if (!pf) {
        fprintf(stderr, "flight_render: no %s (flight recorded before points.bin existed?)\n", ppath.c_str());
        return 1;
    }
    int H = (int)lrint((double)W * fh / fw) & ~1;   // высота — с тем же соотношением сторон, чётная (NV12)
    long psize = file_size(ppath.c_str());

    // Чтение: ffmpeg раскодирует видео платы и сразу уменьшит до W×H, отдаёт серые кадры.
    std::string intermediate=out+".render.XXXXXX";
    int tmp_fd=mkstemp(intermediate.data());
    if (tmp_fd<0) { fclose(pf); return 1; }
    close(tmp_fd);
    struct Cleanup { std::string path; ~Cleanup() { unlink(path.c_str()); } } cleanup{intermediate};
    std::string dec = "ffmpeg -hide_banner -loglevel error -i '" + vpath + "' -fps_mode passthrough -f rawvideo -pix_fmt gray -s " +
                      std::to_string(W) + "x" + std::to_string(H) + " -";
    // Запись: кадры NV12 → H.264 (libx264) в mp4, faststart — чтобы браузер начинал играть сразу.
    std::string enc = "ffmpeg -hide_banner -loglevel error -y -f rawvideo -pix_fmt nv12 -s " + std::to_string(W) +
                      "x" + std::to_string(H) + " -r 30 -i - -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "
                      "-bf 0 -f mp4 '" + intermediate + "'";
    FILE *din = popen(dec.c_str(), "r");
    FILE *eout = popen(enc.c_str(), "w");
    if (!din || !eout) {
        fprintf(stderr, "flight_render: cannot start ffmpeg\n");
        return 1;
    }
    printf("render: %s -> %s (%dx%d, frame %dx%d)\n", dir.c_str(), out.c_str(), W, H, fw, fh);
    fflush(stdout);

    cv::Mat y(H, W, CV_8UC1), uv(H / 2, W / 2, CV_8UC2), band_y, band_uv;
    std::map<int, std::vector<cv::Point2f>> hist;   // хвосты: номер точки → её последние положения
    SnapFrame f;
    double t0 = -1;
    std::vector<int64_t> rendered_times;
    int n_rec = 0, n_all = 0, last_pct = -1;
    bool have = snaplog_read(pf, f);
    while (indexed ? n_rec < (int)confirmed.size() : have) {
        bool match = have;
        if (have && (!indexed || f.frame <= confirmed[n_rec])) {
            ++n_all;
            if (t0 < 0) t0 = indexed ? std::min(f.t, times.front()*1e-6) : f.t;
            // Хвосты: каждой точке добавляем её положение (как tracker.cpp делает каждый кадр); исчезнувшие — забываем.
            std::map<int, std::vector<cv::Point2f>> next;
            for (size_t i = 0; i < f.pts.size(); i++) {
                std::vector<cv::Point2f> tr;
                auto it = hist.find(f.pts[i].id);
                if (it != hist.end()) tr.swap(it->second);
                tr.push_back(f.pts[i].q);
                if ((int)tr.size() > TRAIL_LEN) tr.erase(tr.begin());
                f.pts[i].trail = tr;
                next[f.pts[i].id].swap(tr);
            }
            hist.swap(next);
            if (indexed ? f.frame < confirmed[n_rec] : !f.rec) {
                have = snaplog_read(pf, f);
                continue;
            }
            if (indexed && llround(f.t*1e6) != times[n_rec]) {
                fprintf(stderr, "flight_render: capture time mismatch at %d\n", f.frame);
                return 1;
            }
        } else {
            if (!independent) {
                if (!have) break;
                fprintf(stderr, "flight_render: missing snapshot\n");
                return 1;
            }
            match = false;
        }
        if (fread(y.data, 1, (size_t)W * H, din) != (size_t)W * H) break;   // видео кончилось раньше журнала
        rendered_times.push_back(indexed ? times[n_rec] : llround(f.t*1e6));
        n_rec++;
        uv.setTo(cv::Scalar(128, 128));             // серая картинка
        Overlay ov{y, uv, W / (float)fw};
        if (match) {
            tracker_set_snapshot(f.s, f.pts);
            tracker_draw(ov);
            render_band(band_y, band_uv, W, f, t0);
            band_y.copyTo(y.rowRange(0, band_y.rows));
            band_uv.copyTo(uv.rowRange(0, band_uv.rows));
        } else {
            char label[96];
            snprintf(label, sizeof(label), "frame %d   t %.2f s   VO: no snapshot",
                     confirmed[n_rec-1], (times[n_rec-1]-times.front())*1e-6);
            y.rowRange(0, ov_line_height(W)+2).setTo(cv::Scalar(16));
            ov_text(ov, 0, label, OV_YELLOW);
        }
        fwrite(y.data, 1, (size_t)W * H, eout);
        fwrite(uv.data, 1, (size_t)W * H / 2, eout);

        if (match) have = snaplog_read(pf, f);
        int pct = psize > 0 ? (int)(100.0 * ftell(pf) / psize) : 0;
        if (pct / 5 != last_pct / 5) {              // ход — каждые 5 %
            printf("render: %d %%  (frame %d)\n", pct, indexed ? confirmed[n_rec-1] : f.frame);
            fflush(stdout);
            last_pct = pct;
        }
    }
    fclose(pf);
    pclose(din);
    int rc = pclose(eout);
    if ((independent && n_rec != (int)confirmed.size()) || rc != 0 || !flight_mux(intermediate, out, rendered_times)) return 1;
    printf("render: done, %d video frames (%d journal records) -> %s\n", n_rec, n_all, out.c_str());
    return 0;
}
