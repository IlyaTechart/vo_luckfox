/**
 * @file vo_replay.cpp
 * @brief Единый покадровый повтор бортового VO (ФК, ФК с KLT или ZNCC) для ПК и платы RV1106.
 *
 * Читает настройки из vo.cfg (плюс необязательные переопределения -ключ значение из командной строки),
 * расписание экспозиций и телеметрию контроллера из meta.txt, поток дальномера из laser.txt,
 * при наличии --gyro gyro.txt — время экспозиций и отсчёты IMU0
 * и кадры яркости Y из stdin либо по TCP (--listen ПОРТ на плате).
 * ПК: --pack-128 готовит поток 128×72 с областью пятна для --usb-128 на RV1106.
 * Для исследования на ПК и RV1106 добавьте --gyro gyro.txt и --phase-study heading|position|both.
 * Выводит в stdout покадровую таблицу с метрическими координатами, оптическими пикселями и временем кадра.
 *
 * Запуск на ПК:
 *   ./desktop/build/vo_replay vo.cfg meta.txt laser.txt [--range A B] [--pc-25fps] [-ключ значение ...] < raw_y
 * Запуск на плате RV1106:
 *   /userdata/bench/vo_replay vo.cfg meta.txt laser.txt --listen 9000 [--range A B] [-ключ значение ...]
 */
#include "tracker.h"
#ifdef BASE_KLT
#include "klt.h"
#endif
#include "phase_masked.h"
#include "../src/vo_phase/phase_pyramid.h"
#ifdef VO_FIVE
#include "../src/vo_phase/five.h"
static FiveHeight five_history; ///< Завершённые результаты дальномера в ПК-повторе.
#endif
#include "phase_size.h"
#include "phase_profile.h"
#include "ortho.h"
#include "laser_spot.h"
#include "capture_id.h"
#include "metric_track.h"
#include "phase_heading.h"

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#ifdef VO_MULTI_REPLAY
#include "ortho_method.h"
#include "../src/vo_klt/ortho_lk.h"
#endif
#ifdef VO_REPLAY_DMA
#include "replay_dma.h"
#include "rve_lk.h"
#endif
static FILE *csv=stdout; ///< Отдельный дескриптор без служебных сообщений библиотек Rockchip.

/// Текущие оптические показатели кадра для совместной записи с выходом MetricTrack.
struct FrameOptical {
    double rotation = 0; ///< Поправка шага по гироскопу, рад.
    double px_x = 0;   ///< Накопленная координата X трекера в пикселях.
    double px_y = 0;   ///< Накопленная координата Y трекера в пикселях.
    double psi = 0;    ///< Внутренний курс трекера, рад.
    double resp = 0;   ///< Отклик корреляции на кадре.
    double ms = 0;     ///< Время обработки кадра (уменьшение + трекер), мс.
};

static bool position_study=false; ///< Включено только явным параметром стенда.
static std::deque<std::pair<int, FrameOptical>> g_opt_queue; ///< Очередь оптических величин по id экспозиции (MetricTrack буферизует шаги в ожидании лазера).
static int g_min_emit_id = -1; ///< Минимальный id кадра для печати в stdout при частичном прогоне --range.

/**
 * @brief Монотонное время в миллисекундах для замера скорости на ПК и RV1106.
 * @return Время CLOCK_MONOTONIC, мс.
 */
static double monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec * 1e-6;
}

/**
 * @brief Гарантированно прочитать ровно size байт из файлового дескриптора (труба или TCP-сокет).
 * @param fd Дескриптор потока кадров.
 * @param dst Буфер назначения.
 * @param size Число байт (размер плоскости Y).
 * @return true, если прочитан полный кадр; false при ошибке или раннем EOF.
 */
static bool read_exact(int fd, unsigned char *dst, size_t size)
{
    size_t done = 0;
    while (done < size) {
        ssize_t n = read(fd, dst + done, size - done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        done += (size_t)n;
    }
    return true;
}

static constexpr uint32_t PATCH_MAGIC = 0x59313250; ///< Y12P содержит исходный центр сразу после малой яркости.
static constexpr uint32_t SMALL_MAGIC = 0x59313238; ///< Метка Y128. За ней номер в потоке и прямоугольник пятна.

#if defined(VO_MULTI_REPLAY) && !defined(VO_REPLAY_DMA)
/** @brief Уменьшить кадры до ортообработки тем же кодом, что и на борту.
 * @param center Добавить область для уточнения сдвига на принимающей стороне.
 * @return Ноль при полном вводе и выводе без ошибок. */
static int pack_small(bool center)
{
    cv::Mat gray(1080,1920,CV_8UC1), small, patch;
    unsigned index=0;
    cv::setNumThreads(1);
    for (;;) {
        const size_t bytes=fread(gray.data,1,gray.total(),stdin);
        if (!bytes && feof(stdin) && !ferror(stdin)) break;
        if (bytes!=gray.total()) return 6;
        const cv::Rect spot=m01_spot(gray);
        phase_resize_area(gray,small,{128,72});
        const uint32_t head[]={htonl(center ? PATCH_MAGIC : SMALL_MAGIC),htonl(index++),htonl(spot.x),
                               htonl(spot.y),htonl(spot.width),htonl(spot.height)};
        if (fwrite(head,sizeof(head),1,stdout)!=1 ||
            fwrite(small.data,small.total(),1,stdout)!=1) return 6;
        if (center) {
            gray(PHASE_PATCH).copyTo(patch);
            if (fwrite(patch.data,patch.total(),1,stdout)!=1) return 6;
        }
    }
    return index && fflush(stdout)==0 ? 0 : 6;
}
#endif

/** @brief Проверить порядковый номер и границы до передачи маски в ФК.
 * @param fd Сокет или файл.
 * @param index Номер кадра от начала потока.
 * @param spot Маска в координатах 1920×1080.
 * @param small Готовая яркость 128×72.
 * @param patch Область исходника, пустая для старого формата Y128.
 * @return Успех при полном корректном пакете. */
static bool read_small(int fd, unsigned index, cv::Rect &spot, cv::Mat &small, cv::Mat &patch)
{
    uint32_t h[6];
    if (!read_exact(fd,reinterpret_cast<unsigned char *>(h),sizeof(h))) return false;
    for (auto &value : h) value=ntohl(value);
    if ((h[0]!=SMALL_MAGIC && h[0]!=PATCH_MAGIC) || h[1]!=index || h[2]>1920 || h[3]>1080 ||
        h[4]>1920-h[2] || h[5]>1080-h[3]) return false;
    spot=cv::Rect(h[2],h[3],h[4],h[5]);
    small.create(72,128,CV_8UC1);
    if (!read_exact(fd,small.data,small.total())) return false;
    if (h[0]==SMALL_MAGIC) {
        patch.release();
        return true;
    }
    patch.create(PHASE_PATCH.size(),CV_8UC1);
    return read_exact(fd,patch.data,patch.total());
}

/**
 * @brief Открыть слушающий TCP-сокет и дождаться одного входящего подключения с ПК.
 * @param port TCP-порт (обычно 9000).
 * @return Дескриптор клиентского сокета или -1 при ошибке.
 */
static int accept_one_tcp(int port)
{
    int srv = socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) return -1;
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    // На одном ядре приём следующего кадра конкурирует с вычислением текущего.
    // Ограничиваем очередь входящих данных, не меняя формат потока.
    const int bytes = 32 * 1024;
    if (setsockopt(srv, SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes)) < 0) {
        close(srv);
        return -1;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((uint16_t)port);

    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(srv, 1) < 0) {
        close(srv);
        return -1;
    }
    fprintf(stderr, "vo_replay: listening on TCP port %d\n", port);
    int cli = accept(srv, nullptr, nullptr);
    close(srv);
    return cli;
}

/**
 * @brief Применить один ключ конфигурации (как из vo.cfg, так и из командной строки).
 * @param key Имя ключа с ведущим дефисом (например, "-phase-ortho").
 * @param value Строковое значение ключа.
 * @param camera Выбранный профиль камеры ("imx290" или "imx462").
 * @param ortho Флаг ортопроекции ФК.
 * @param undistort Флаг коррекции дисторсии обычной ФК.
 * @param lens_imx290 Строка профиля объектива IMX290.
 * @param lens_imx462 Строка профиля объектива IMX462.
 * @param hfov_imx290 Горизонтальный угол обзора IMX290, градусы.
 * @param hfov_imx462 Горизонтальный угол обзора IMX462, градусы.
 * @return true при корректном значении.
 */
static bool apply_setting(const std::string &key, const std::string &value,
                          std::string &camera, bool &ortho, bool &undistort,
                          std::string &lens_imx290, std::string &lens_imx462,
                          double &hfov_imx290, double &hfov_imx462)
{
#ifdef VO_REPLAY_DMA
    if (key=="-rve-mineig") {
        char *end=nullptr;
        const long thr=strtol(value.c_str(),&end,10);
        if (value.empty() || *end || thr<0 || thr>65535) return false;
        rve_lk_set_min_eig(int(thr));
    }
#endif
    if (tracker_option(key.c_str(), value.c_str()) < 0) return false;
    if (key == "-camera") camera = value;
    else if (key == "-phase-ortho") ortho = (value == "1");
    else if (key == "-phase-undistort") undistort = (value == "1");
    else if (key == "-klt-lens-imx290") lens_imx290 = value;
    else if (key == "-klt-lens-imx462") lens_imx462 = value;
    else if (key == "-cam-hfov-imx290") hfov_imx290 = std::stod(value);
    else if (key == "-cam-hfov") hfov_imx462 = std::stod(value);
    return true;
}

/**
 * @brief Вывести строку CSV с итоговым метрическим и оптическим состоянием кадра.
 * @param r Результат MetricTrack для кадра.
 */
static void emit_csv(const MetricResult &r)
{
    if (g_min_emit_id >= 0 && r.frame < g_min_emit_id) return;
#ifdef VO_FIVE
    if (five_stage>=14 && five_stage<=16)
        five_push(five_history,r.laser_session,r.t,
                  !strcmp(r.src,"jc02") && !strcmp(r.reason,"laser_confirmed") ? r.h : NAN);
#endif
    FrameOptical opt{};
    while (!g_opt_queue.empty() && g_opt_queue.front().first != r.frame) {
        g_opt_queue.pop_front();
    }
    if (!g_opt_queue.empty() && g_opt_queue.front().first == r.frame) {
        opt = g_opt_queue.front().second;
        g_opt_queue.pop_front();
    }
    fprintf(csv,"%d,%.9f,%.8f,%.8f,%.8f,%d,%.5f,%s,%.4f,%.4f,%.6f,%.4f,%.3f,%.9f,%s",
           r.frame, r.t, r.x, r.y, r.dist, r.mode, r.h, r.reason,
           opt.px_x, opt.px_y, opt.psi, opt.resp, opt.ms, opt.rotation, r.src);
    if (position_study)
        fprintf(csv,",%.8f,%.8f,%.6f",r.current_x,r.current_y,r.mean_age_s);
    fputc('\n',csv);
}

/**
 * @brief Точка входа покадрового повтора VO.
 * @param argc Число аргументов.
 * @param argv vo.cfg, meta.txt, laser.txt и необязательные флаги/переопределения.
 * @return 0 при успешной обработке всех ожидаемых кадров.
 */
int main(int argc, char **argv)
{
#if defined(VO_MULTI_REPLAY) && !defined(VO_REPLAY_DMA)
    if (argc==2 && !strcmp(argv[1],"--pack-128")) return pack_small(false);
    if (argc==2 && !strcmp(argv[1],"--pack-128-center")) return pack_small(true);
#endif
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <vo.cfg> <meta.txt> <laser.txt> [--mode phase|klt|ccorr] [--phase-study heading|position|both] [--legacy|--spatial-only] [--listen PORT [--frame-ack] | --pc-25fps] [--range START END] [-key val ...]\n", argv[0]);
        return 1;
    }

    // Раздельные исполняемые файлы изолируют глобальные состояния полевых трекеров.
    bool legacy=false, spatial_only=false;
    const char *mode = "phase";
    int listen_port = 0;
    bool frame_ack = false;
    bool pc_25fps = false;
    bool usb_128 = false;
    bool heading_study = false;
    double first_ms = 0;
    const char *gyro_path = nullptr;
    int start_ord = 0;
    int end_ord = 2000000000;
    std::vector<std::pair<std::string, std::string>> overrides;

    for (int i = 4; i < argc; i++) {
        if (!strcmp(argv[i],"--phase-study") && i+1<argc) {
            const char *study=argv[++i];
            heading_study=!strcmp(study,"heading") || !strcmp(study,"both");
            position_study=!strcmp(study,"position") || !strcmp(study,"both");
            if (!heading_study && !position_study) return 1;
        } else if (!strcmp(argv[i],"--usb-128")) usb_128=true;
        else if (!strcmp(argv[i],"--legacy")) legacy=true;
        else if (!strcmp(argv[i],"--spatial-only")) spatial_only=true;
        else if (!strcmp(argv[i], "--mode") && i+1 < argc) {
            mode = argv[++i];
            if (strcmp(mode,"phase") && strcmp(mode,"klt") && strcmp(mode,"ccorr")) return 1;
        } else if (strcmp(argv[i], "--listen") == 0 && i + 1 < argc) {
            listen_port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--frame-ack") == 0) {
            frame_ack = true;
        } else if (strcmp(argv[i], "--pc-25fps") == 0) {
            pc_25fps = true;
        } else if (strcmp(argv[i], "--gyro") == 0 && i + 1 < argc) {
            gyro_path = argv[++i];
        } else if (strcmp(argv[i], "--range") == 0 && i + 2 < argc) {
            start_ord = atoi(argv[++i]);
            end_ord = atoi(argv[++i]);
        } else if (argv[i][0] == '-' && i + 1 < argc) {
            std::string k = argv[i];
            if (k.size() > 2 && k[0] == '-' && k[1] == '-') k.erase(0, 1);
            overrides.emplace_back(k, argv[++i]);
        } else {
            fprintf(stderr, "vo_replay: unknown or incomplete option '%s'\n", argv[i]);
            return 1;
        }
    }

    if ((legacy || spatial_only) && !strcmp(mode,"phase")) return 1;
    if ((heading_study || position_study) && (strcmp(mode,"phase") || !gyro_path))
        return 1;
    if (usb_128 && (legacy || frame_ack || pc_25fps || strcmp(mode,"phase"))) return 1;
    if (legacy && spatial_only) return 1;
#if !defined(BASE_KLT) && !defined(BASE_CCORR)
#ifdef VO_REPLAY_DMA
    if (legacy) return 1;
#endif
    if (legacy && strcmp(mode,"phase")) {
        char file[4096];
        ssize_t n = readlink("/proc/self/exe",file,sizeof(file)-1);
        if (n<1 || n>=ssize_t(sizeof(file)-1)) return 2;
        file[n] = 0;
        std::string target = std::string(file)+"_"+mode;
        execv(target.c_str(),argv);
        perror(target.c_str());
        return 2;
    }
#endif
#ifdef VO_MULTI_REPLAY
    ortho_method()=!strcmp(mode,"klt") ? VO_KLT : !strcmp(mode,"ccorr") ? VO_CCORR : VO_PHASE;
#ifdef VO_REPLAY_DMA
    csv=fdopen(dup(STDOUT_FILENO),"w");
    if (!csv || dup2(STDERR_FILENO,STDOUT_FILENO)<0) return 8;
    if (!usb_128) {
        if (!replay_dma_open({1920,1080})) return 8;
        atexit(replay_dma_close);
    }
    rve_lk_set_min_eig(40);
#endif
#endif
    fprintf(stderr,"MODE %s\n",mode);
    if (frame_ack && listen_port<=0) return 1;
    if (pc_25fps && listen_port > 0) return 1;
    std::ifstream cfg(argv[1]), laser(argv[3]);
    FILE *gyro = gyro_path ? fopen(gyro_path, "r") : nullptr;
    if (gyro_path && !gyro) { perror(gyro_path); return 2; }
    PhaseHeading heading{};
    FILE *meta = fopen(argv[2], "r");
    if (!cfg || !meta || !laser || start_ord < 0 || end_ord < start_ord) {
        fprintf(stderr, "vo_replay: failed to open input files or invalid range\n");
        return 2;
    }

    cv::setNumThreads(1);

    std::string camera = "imx290";
    bool ortho = false;
    bool undistort = false;
    std::string lens_imx290 = "0", lens_imx462 = "0";
    double hfov_imx290 = 83.0, hfov_imx462 = 90.0;

    for (std::string line, key, value; std::getline(cfg, line);) {
        std::istringstream tokens(line.substr(0, line.find('#')));
        if (!(tokens >> key >> value)) continue;
        if (key.size() > 2 && key[0] == '-' && key[1] == '-') key.erase(0, 1);
        if (!apply_setting(key, value, camera, ortho, undistort,
                           lens_imx290, lens_imx462, hfov_imx290, hfov_imx462)) {
            fprintf(stderr, "vo_replay: invalid setting %s %s\n", key.c_str(), value.c_str());
            return 3;
        }
    }
    for (const auto &kv : overrides) {
        if (!apply_setting(kv.first, kv.second, camera, ortho, undistort,
                           lens_imx290, lens_imx462, hfov_imx290, hfov_imx462)) {
            fprintf(stderr, "vo_replay: invalid override %s %s\n", kv.first.c_str(), kv.second.c_str());
            return 3;
        }
    }

#ifdef VO_MULTI_REPLAY
    if (ortho_method()==VO_KLT) {
        if (tracker_params()->phase_width>128 || !ortho_lk_open()) return 8;
        atexit(ortho_lk_close);
    }
#endif
    const bool is_imx290 = (camera == "imx290");
    const double hfov = is_imx290 ? hfov_imx290 : hfov_imx462;
    const std::string &lens_str = is_imx290 ? lens_imx290 : lens_imx462;
    if (!(hfov > 0.0 && hfov < 180.0)) return 3;

#if defined(BASE_KLT) || defined(BASE_CCORR)
    ortho = undistort = false;
#endif
#ifndef BASE_KLT
    phase_ortho_lens = KltLens{};
    phase_rectify_lens = KltLens{};
    if (ortho) {
        if (!klt_lens_parse(lens_str.c_str(), phase_ortho_lens) || phase_ortho_lens.fx <= 0) {
            fprintf(stderr, "vo_replay: valid lens profile required for -phase-ortho 1\n");
            return 3;
        }
    } else if (undistort && lens_str != "0") {
        if (!klt_lens_parse(lens_str.c_str(), phase_rectify_lens)) {
            fprintf(stderr, "vo_replay: invalid lens profile for -phase-undistort 1\n");
            return 3;
        }
    }

#else
    // Детерминированный запуск исходного KLT без фонового конвейера камеры.
    klt_params()->fill_async = 0;
#endif
    const double focal = 960.0 / tan(hfov * CV_PI / 360.0);
    tracker_params()->imu_axes = ImuAxes::BodyFRD;
    tracker_reset();
    tracker_set_focal(focal);
    if ((heading_study || position_study) && !ortho) return 3;
    const int width = tracker_params()->phase_width;
    if (usb_128 && (!ortho || (width != 64 && width != 128))) return 3;

    // Резервная высота и прогноз пауз одинаковы для трёх современных режимов.
    MetricTrack metric(focal,legacy && !strcmp(mode,"ccorr"),!legacy,
                       !strcmp(mode,"klt") ? MetricTrack::KLT :
                       !strcmp(mode,"ccorr") ? MetricTrack::ZNCC : MetricTrack::PHASE);
    M01Reading reading{};
    M01History history{};
    auto read_laser = [&]() {
        return bool(laser >> reading.t >> reading.mm >> reading.session >> reading.seq);
    };
    bool has_laser = read_laser();

    int stream_fd = STDIN_FILENO;
    if (listen_port > 0) {
        stream_fd = accept_one_tcp(listen_port);
        if (stream_fd < 0) {
            fprintf(stderr, "vo_replay: TCP accept failed on port %d\n", listen_port);
            fclose(meta);
            return 4;
        }
    }

    cv::Mat gray(1080, 1920, CV_8UC1), mid, small, patch;
    bool packed_five=false;
#ifdef VO_FIVE
    double previous_time=NAN;
    const char *stage=getenv("VO_FIVE_STAGE");
    if (stage) {
        if (strspn(stage,"0123456789")!=strlen(stage) || !*stage || strlen(stage)>2 || atoi(stage)>22) return 9;
        five_stage=atoi(stage);
    }
    const char *path=getenv("VO_CROPS");
    FILE *crops=path ? fopen(path,"rb") : nullptr;
    if (path && (!crops || !usb_128 || listen_port>0)) return 9;
    packed_five=crops!=nullptr;
    if (five_stage && ((usb_128 && !packed_five) || listen_port>0 ||
        strcmp(mode,"phase") || !phase_pyramid_enabled(gray.size()))) return 9;
    if (packed_five || five_stage)
        five_strip.create(5*PHASE_PATCH.height,PHASE_PATCH.width,CV_8UC1);
#endif
#ifndef BASE_KLT
    const cv::Size ortho_src_size = phase_source_size(gray.size(), tracker_params()->phase_width);
    const cv::Size regular_size = phase_copy_size(gray.size(), tracker_params()->phase_width);
#endif

    int ordinal = 0, id = 0, valid = 0, epoch = 0, count = 0, processed = 0;
    double t = 0, roll = 0, pitch = 0, yaw = 0, height = 0, tilt_t = 0;
    double continuous_yaw = NAN;

    fprintf(csv,"frame,t,x,y,dist,mode,h,reason,px_x,px_y,psi,resp,ms,rotation_rad,src%s\n",
            position_study ? ",current_x,current_y,mean_age_s" : "");

    while (fscanf(meta, "%d%d%lf%d%lf%lf%lf%lf%d%lf",
                  &ordinal, &id, &t, &valid, &roll, &pitch, &yaw, &height, &epoch, &tilt_t) == 10) {
        if (ordinal != count++) {
            fclose(meta);
            if (listen_port > 0) close(stream_fd);
            return 5;
        }

        // Продвигаем историю дальномера до момента экспозиции (включая кадры до start_ord, чтобы сохранился стартовый ноль).
        while (has_laser && reading.t <= t) {
            if (history.count && history.samples[history.count - 1].session != reading.session)
                history.count = 0;
            if (history.count == M01_HISTORY_SIZE) {
                std::move(history.samples + 1, history.samples + history.count, history.samples);
                --history.count;
            }
            history.samples[history.count++] = reading;
            has_laser = read_laser();
        }

        const double rad = CV_PI / 180.0;
        if (valid) {
            continuous_yaw = std::isfinite(continuous_yaw)
                ? continuous_yaw + std::remainder(yaw - continuous_yaw, 360.0)
                : yaw;
        }

        PhaseGyro samples[32];
        int n = 0, index = -1;
        double exposure = t;
        if (gyro) {
            if (fscanf(gyro, "%d%lf%d", &index, &exposure, &n) != 3 ||
                index != ordinal || n < 0 || n > 32) return 5;
            for (int i=0; i<n; ++i) {
                PhaseGyro &v = samples[i];
                if (fscanf(gyro, "%lf%lf%lf", &v.t, &v.y, &v.z) != 3 || v.t > exposure) return 5;
            }
        }
        if (ordinal < start_ord) {
            // Прогреваем MetricTrack с начала записи (без чтения кадров), чтобы зафиксировать тот же стартовый ноль JC02.
            metric.update({id, TM_LOST, t, 0.0, 0.0, height, (unsigned)epoch,
                           false, false, tilt_t, metric_beam_down(roll * rad, pitch * rad)},
                          history, nullptr);
            continue;
        }
        if (ordinal > end_ord) continue;

        if (ordinal == start_ord) g_min_emit_id = id;

        cv::Rect spot;
        unsigned char *dst=gray.data;
#ifdef VO_REPLAY_DMA
        if (!usb_128) dst=replay_dma_begin();
#endif
        if (usb_128 ? !read_small(stream_fd,processed,spot,small,patch)
                    : (!dst || !read_exact(stream_fd,dst,gray.total()))) {
            fprintf(stderr, "vo_replay: premature EOF on frame ordinal %d (id %d)\n", ordinal, id);
            fclose(meta);
            if (listen_port > 0) close(stream_fd);
            return 6;
        }

#ifdef VO_FIVE
        if (five_stage>=14 && five_stage<=16) {
            five_expansion=five_forecast(five_history,t,t-previous_time);
            previous_time=t;
        }
        if (packed_five) {
            if (fread(five_strip.data,five_strip.total(),1,crops)!=1) return 9;
            patch=five_patch(0);
        } else if (!usb_128 && !five_strip.empty()) {
            for (int i=0;i<5;i++) gray(PHASE_PATCH+five_offset[i]).copyTo(five_patch(i));
        }
#endif
        // Декодируем заранее. План от первого кадра исключает накопление времени ФК и сна.
        // Для VO и датчиков сохраняем исходную t, включая разрывы в записи.
        if (pc_25fps || (usb_128 && !packed_five)) {
            if (!processed) first_ms = monotonic_ms();
            const double due_ms = first_ms + 40.0 * processed;
            double left_ms;
            while ((left_ms = due_ms - monotonic_ms()) > 0)
                usleep((useconds_t)ceil(1000.0 * left_ms));
        }
        ImuSample imu{valid, roll * rad, pitch * rad, continuous_yaw * rad};
        trace_set_capture(id);

        PhaseProfile &prof = phase_profile();
        prof = {};
        const double t0 = monotonic_ms();
#ifdef VO_REPLAY_DMA
        if (!usb_128) gray=replay_dma_finish();
        if (gray.empty()) return 8;
#endif
        double stamp = phase_clock();
        const double rotation = gyro && ortho ? phase_heading_update(heading, exposure,
            epoch, roll*rad, pitch*rad, valid ? yaw*rad : NAN, samples, n,
            tracker_params()->gyro_bias_y, tracker_params()->gyro_bias_z, height, heading_study) : 0;
        prof.heading = phase_clock()-stamp;
        stamp = phase_clock();
        if (!usb_128) spot=m01_spot(gray);
        prof.spot = phase_clock()-stamp;
        stamp = phase_clock();
#ifdef BASE_KLT
        tracker_update(gray,-1,t,valid ? &imu : nullptr,NAN,spot);
#else
        if (ortho) {
            if (!usb_128) phase_resize_area(gray, small, ortho_src_size);
        } else {
            // Двухступенчатое приближение RGA 1920x1080 -> 320x180 -> 64x36 (см. docs/flight_replay.md).
            if (regular_size.width == 64 && regular_size.height == 36) {
                cv::resize(gray, mid, cv::Size(320, 180), 0, 0, cv::INTER_AREA);
                cv::resize(mid, small, regular_size, 0, 0, cv::INTER_AREA);
            } else {
                cv::resize(gray, small, regular_size, 0, 0, cv::INTER_AREA);
            }
        }
        prof.resize = phase_clock()-stamp;
        if (!usb_128 && phase_pyramid_enabled(gray.size())) patch=gray(PHASE_PATCH);
        if (usb_128 && !processed && phase_pyramid_enabled(gray.size()) && patch.empty())
            fprintf(stderr,"Y128 without center: phase pyramid disabled for this frame format\n");
        phase_update_prepared(small, gray.size(), t, valid ? &imu : nullptr, spot, patch);
#endif
        const double elapsed_ms = monotonic_ms() - t0;

        const auto &s = *tracker_state();
        const double noise=position_study ? phase_noise_weight(heading.rate_energy,height) : NAN;
        g_opt_queue.push_back({id, {rotation, s.X, s.Y, s.psi, s.phase.response, elapsed_ms}});

        stamp = phase_clock();
        metric.update({id, s.mode, t, s.X, s.Y, height, (unsigned)epoch,
                       s.mode != TM_LOST && !s.no_height, !!s.initialized,
                       tilt_t, metric_beam_down(roll * rad, pitch * rad), {}, rotation,
                       gyro && ortho && valid ? roll*rad : NAN, pitch*rad, s.psi, noise},
                      history, emit_csv);
        prof.metric = phase_clock()-stamp;
        if (pc_25fps || (usb_128 && !packed_five))
            fprintf(stderr, "PACE %d %.6f %.6f\n", id, t0 - first_ms, monotonic_ms() - first_ms);
#ifndef BASE_KLT
        if (usb_128 && !packed_five) {
            // Время всех попыток ФК на экспозиции, включая орто и повторные опоры.
            if (!processed)
                fprintf(stderr,"PHASE input=%dx%d grid=%dx%d\n",small.cols,small.rows,
                        regular_size.width,regular_size.height);
            fprintf(stderr,"PHASE_MS %d %.6f\n",id,s.phase.ms);
        }
#endif
        phase_report(id);
        // ПК ждёт завершения обработки перед передачей следующей экспозиции.
        if (frame_ack && send(stream_fd, "+", 1, MSG_NOSIGNAL) != 1) return 6;
        processed++;
    }

#ifdef VO_FIVE
    if (crops && (fgetc(crops)!=EOF || ferror(crops) || fclose(crops))) return 9;
#endif
    if (gyro) fclose(gyro);
    metric.finish(emit_csv);

    unsigned char extra = 0;
    const bool at_eof = (read(stream_fd, &extra, 1) == 0);
    if (listen_port > 0) close(stream_fd);
    const bool ok = (processed > 0 && feof(meta) && at_eof && fflush(csv) == 0);
    fclose(meta);
#ifdef VO_MULTI_REPLAY
    const OrthoStats &stats=ortho_stats();
    fprintf(stderr,"MEASURE pairs=%u valid=%u phase_pairs=%u\n",stats.pairs,stats.valid,stats.phase_pairs);
#ifdef VO_REPLAY_DMA
    if (fclose(csv)) return 7;
#endif
#endif
    return ok ? 0 : 7;
}
