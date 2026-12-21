/**
 * @file flight_research.cpp
 * @brief Повторный анализ N выбранных кадров полёта на ПК: общий трекер и фазовая корреляция.
 * Запуск: flight_research ПАПКА РЕЖИМ ПОРОГ_ВЫСОТЫ ШИРИНА_ФАЗЫ УВЕРЕННОСТЬ КРЕН ТАНГАЖ КУРС ЗНАК_R ЗНАК_P ЗНАК_Y HFOV H0 ПОКОЙ ACC_TOL GYRO_TOL FDW FEIG ROT_MAX HEADING AUTO_TUNE LOW_ALGO HIGH_ALGO.
 * Вход: 000001.png… и meta.csv; выход: result.csv и out_000001.jpg… .
 * Высота переключает только экспериментальные оценки; алгоритм платы не меняется.
 * Дополнительно считается masked phase; её поля masked_* идут в CSV. VO_PHASE_MASKED=1 выбирает её для пути,
 * VO_PHASE_MIN_OVERLAP/CROP/PSR задают экспериментальные пороги.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include "tracker.h"
#include "sensor_filter.h"
#ifndef RESEARCH_BOARD
#include "board_timing.h"
#include <memory>
#endif
#include "feature_grid.h"
#include "remote.h"
#include "phase_masked.h"
#include "overlay.h"
#include <unistd.h>
#include <sys/socket.h>
#ifdef RESEARCH_BOARD
#include "rk_mpi_sys.h"
#endif

#ifdef RESEARCH_BOARD
/** @brief Владеет ячейками RVE одного прогона, включая досрочный выход из run_frames. */
struct ResearchRve {
    RveLk *full = nullptr;   ///< Кадры для точного поиска.
    RveLk *small = nullptr;  ///< Уменьшенные кадры для грубой оценки.

    /** @brief Дождаться последнего читателя кадров до освобождения ячеек. */
    ~ResearchRve() {
        tracker_stop_fill();
        rve_lk_close(small);
        rve_lk_close(full);
    }
};
#endif

static constexpr int INPUT_SWEEP_BLOCK = 4;  ///< Общий блок декодированных кадров для процессов ПК.
static const int RESEARCH_PORT = 9001;  ///< Отдельный порт исследования; 9000 занят протоколом синтетики.

/** @brief Передать блок с длиной uint32. @param fd сокет @param data данные @param size байт @return 0 / -1. */
static int send_block(int fd, const void *data, uint32_t size)
{
    return remote_send(fd,&size,sizeof(size)) || remote_send(fd,data,size) ? -1 : 0;
}

/** @brief Принять ограниченный блок. @param fd сокет @param data буфер @param limit максимум байт @return 0 / -1. */
static int recv_block(int fd, std::string &data, uint32_t limit)
{
    uint32_t size;
    if (remote_recv(fd,&size,sizeof(size)) || size>limit) return -1;
    data.resize(size);
    return remote_recv(fd,data.data(),size);
}

/** @brief Ограничить ожидание сети. @param fd сокет. */
static void socket_timeout(int fd)
{
    timeval timeout = {30,0};
    setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    setsockopt(fd,SOL_SOCKET,SO_SNDTIMEO,&timeout,sizeof(timeout));
}

/** @brief Отрисовать числовой ответ платы поверх исходного кадра. @param gray кадр @param row CSV @return BGR. */
static cv::Mat render_result(const cv::Mat &gray, const std::string &row);

/** @brief Передать кадры плате; в потоковом режиме нарисовать её ответ на ПК.
 * @param argv параметры @param host IP @param metrics_only без JPEG
 * @param local_video 0 PNG, 1 видео на плате, 2 stdin декодера ПК @return код завершения. */
static int board_client(char **argv, const char *host, int metrics_only, int local_video = 0)
{
    int fd = -1;
    for (int i=0;i<100 && fd<0;i++) {
        fd = remote_connect(host,RESEARCH_PORT,1);
        if (fd<0) usleep(100000);
    }
    if (fd<0) return 10;
    socket_timeout(fd);
    for (int i=2;i<24;i++) if (send_block(fd,argv[i],strlen(argv[i]))) return 11;
    if (remote_send(fd,&metrics_only,sizeof(metrics_only))) return 11;
    std::string dir = argv[1], line, row, jpeg;
    std::ifstream meta(dir+"/meta.csv");
    std::ofstream out(dir+"/result.csv");
    if (!meta || !out || recv_block(fd,row,4096)) return 12;
    out << row;
    std::getline(meta,line);
    int n=0;
    while (std::getline(meta,line)) {
        char file[80];
        snprintf(file,sizeof(file),"/%06d.png",++n);
        cv::Mat gray;
        if (local_video==2) {
            gray.create(540,960,CV_8UC1);
            if (fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 13;
        } else if (!local_video) gray=cv::imread(dir+file,cv::IMREAD_GRAYSCALE);
        if (local_video!=1 && gray.empty()) return 13;
        int32_t shape[2] = {local_video?960:gray.cols,local_video?540:gray.rows};
        if (send_block(fd,line.data(),line.size()) || remote_send(fd,shape,sizeof(shape)) ||
            (local_video!=1 && remote_send(fd,gray.data,gray.total())) || recv_block(fd,row,4096)) return 14;
        if (local_video==2) {
            TrackerState state;
            std::vector<TrackerDrawPoint> points;
            float ms=0;
            if (remote_recv_result(fd,state,ms,points)) return 14;
            tracker_set_snapshot(state,points);
            cv::Mat rendered=render_result(gray,row);
            std::vector<uchar> encoded;
            if (rendered.empty() || !cv::imencode(".jpg",rendered,encoded)) return 15;
            jpeg.assign((const char*)encoded.data(),encoded.size());
        } else if (recv_block(fd,jpeg,8*1024*1024)) return 14;
        out << row;
        out.flush();
        if (!metrics_only) {
            snprintf(file,sizeof(file),"/out_%06d.jpg",n);
            std::string temporary=dir+file+".tmp";
            std::ofstream image(temporary,std::ios::binary);
            image.write(jpeg.data(),jpeg.size());
            if (!image) return 15;
            image.close();
            if (rename(temporary.c_str(),(dir+file).c_str())) return 15;
        }
        if (!out) return 15;
        if (n%30==0) { printf("board research: %d frames\n",n); fflush(stdout); }
    }
    send_block(fd,NULL,0);
    close(fd);
    return n>=2 ? 0 : 16;
}

static const double HEIGHT_HYSTERESIS_M = 1.0;  ///< Полуширина фиксированной зоны переключения, м.

/** @brief Прочитать числовую строку CSV, пустые поля сохранить как NaN.
 * @param line строка CSV @return числовые поля */
static std::vector<double> numbers(const std::string &line)
{
    std::vector<double> v;
    std::stringstream s(line);
    std::string x;
    while (std::getline(s, x, ',')) v.push_back(x.empty() ? NAN : atof(x.c_str()));
    return v;
}

/** @brief Штатная отладка vo на копии кадра, включая пять строк состояния.
 * @param gray исходный кадр @param image цветные точки/хвосты @param band полоса диагностики
 * @param frame номер кадра @param ms время вычислений. */
static void klt_debug(const cv::Mat &gray, cv::Mat &image, cv::Mat &band, int frame, double ms)
{
    Overlay ov;
    ov.y = gray.clone();
    ov.uv = cv::Mat(gray.rows/2,gray.cols/2,CV_8UC2,cv::Scalar(128,128));
    ov.scale = 1;
    tracker_draw(ov);
    cv::cvtColorTwoPlane(ov.y,ov.uv,image,cv::COLOR_YUV2BGR_NV12);
    int height = (6*ov_line_height(gray.cols)+5)&~1;
    ov.y = cv::Mat(height,gray.cols,CV_8U,cv::Scalar(16));
    ov.uv = cv::Mat(height/2,gray.cols/2,CV_8UC2,cv::Scalar(128,128));
    char title[128];
    snprintf(title,sizeof(title),"frame %d  replay  vo %.1f ms",frame,ms);
    ov_text(ov,0,title,OV_WHITE);
    tracker_text(ov,1);
    cv::cvtColorTwoPlane(ov.y,ov.uv,band,cv::COLOR_YUV2BGR_NV12);
}

/** @brief Рисовать ответ вычислителя: снимок KLT или числовой вектор фазы.
 * @param gray исходный кадр @param row CSV платы @return отладочный кадр BGR. */
static cv::Mat render_result(const cv::Mat &gray, const std::string &row)
{
    std::vector<std::string> c;
    std::stringstream input(row);
    std::string value;
    while (std::getline(input,value,',')) c.push_back(value);
    if (c.size()<38) return cv::Mat();
    cv::Mat image,band,canvas;
    if (c[3]=="klt" || (getenv("VO_CORE") && atoi(getenv("VO_CORE"))==1)) {
        klt_debug(gray,image,band,atoi(c[0].c_str())+1,atof(c[13].c_str()));
        cv::vconcat(band,image,canvas);
        return canvas;
    }
    cv::cvtColor(gray,image,cv::COLOR_GRAY2BGR);
    double vx=atof(c[32].c_str()),vy=atof(c[33].c_str());
    if (std::isfinite(vx) && std::isfinite(vy)) {
        cv::Point a(gray.cols/2,gray.rows/2),b(a.x+std::clamp(vx,-10000.,10000.),a.y+std::clamp(vy,-10000.,10000.));
        cv::clipLine(image.size(),a,b);
        cv::arrowedLine(image,a,b,c[4]=="OK"?cv::Scalar(0,220,255):cv::Scalar(0,0,255),2);
        cv::circle(image,a,4,cv::Scalar(255,255,255),1);
    }
    canvas=cv::Mat(72+image.rows,image.cols,CV_8UC3,cv::Scalar(18,18,18));
    image.copyTo(canvas(cv::Rect(0,72,image.cols,image.rows)));
    char text[512];
    snprintf(text,sizeof(text),"H=%.2f m %s/%s step %.2f %.2f px | board %.1f ms",atof(c[2].c_str()),c[3].c_str(),c[4].c_str(),atof(c[5].c_str()),atof(c[6].c_str()),atof(c[13].c_str()));
    cv::putText(canvas,text,cv::Point(8,21),cv::FONT_HERSHEY_SIMPLEX,.5,cv::Scalar(240,240,240),1);
    bool masked=c[3]=="masked";
    snprintf(text,sizeof(text),"camera vector %.2f %.2f px (1x) R %.3f/min %.3f | phase %.1f ms",vx,vy,atof(c[masked?25:11].c_str()),atof(c[34].c_str()),atof(c[masked?29:21].c_str()));
    cv::putText(canvas,text,cv::Point(8,45),cv::FONT_HERSHEY_SIMPLEX,.48,cv::Scalar(200,220,240),1);
    snprintf(text,sizeof(text),"overlap %.2f/%.2f crop %.2f/%.2f PSR %.1f/%.1f IMU %s",atof(c[26].c_str()),atof(c[35].c_str()),atof(c[27].c_str()),atof(c[36].c_str()),atof(c[28].c_str()),atof(c[37].c_str()),c[18]=="1"?"ON":"OFF");
    cv::putText(canvas,text,cv::Point(8,67),cv::FONT_HERSHEY_SIMPLEX,.48,cv::Scalar(200,240,200),1);
    return canvas;
}

/** @brief Записать строку и опубликовать отладочный кадр или снимок для ПК.
 * @param dir папка результата @param fd сокет платы либо -1 @param metrics_only только CSV
 * @param local_video режим входа @param n номер кадра @param gray изображение
 * @param row CSV @param ms время обработки @param out файл CSV @return 0 или код ошибки. */
static int emit_result(const std::string &dir,int fd,int metrics_only,int local_video,int n,
                       const cv::Mat &gray,const char *row,double ms,FILE *out)
{
        if (fd<0) { fputs(row,out); fflush(out); }
        if (metrics_only && fd<0) return 0;
        // Для длинного измерения нужны все результаты, но рисование/JPEG не участвуют в вычислении пути.
        if (metrics_only && fd>=0) {
            if (send_block(fd,row,strlen(row)) || send_block(fd,NULL,0)) return 20;
            return 0;
        }
        tracker_snapshot();
        if (fd>=0 && local_video==2) {
            TrackerState snapshot;
            std::vector<TrackerDrawPoint> points;
            tracker_get_snapshot(snapshot,points);
            if (send_block(fd,row,strlen(row)) || remote_send_result(fd,snapshot,(float)ms,points)) return 20;
            return 0;
        }
        cv::Mat image=render_result(gray,row);
        char file[80];
        snprintf(file,sizeof(file),"/out_%06d.jpg",n);
        if (fd>=0) {
            std::vector<uchar> jpeg;
            if (!cv::imencode(".jpg",image,jpeg) || send_block(fd,row,strlen(row)) ||
                send_block(fd,jpeg.data(),jpeg.size())) return 20;
        } else {
            std::string temporary=dir+file+".tmp.jpg";
            if (!cv::imwrite(temporary,image) || rename(temporary.c_str(),(dir+file).c_str())) return 5;
        }
    return 0;
}

/** @brief Обработать фрагмент; результат по каждой паре кадров и изображения с точками.
 * @param argc число аргументов @param argv параметры запуска @param fd сокет платы или -1
 * @param metrics_only вывод только чисел @param local_video источник пикселей
 * @param width ширина входного кадра @param height высота кадра @return 0 при успехе */
static int run_frames(int argc, char **argv, int fd = -1, int metrics_only = 0, int local_video = 0, int width = 960, int height = 540)
{
    if (argc != 24) { fprintf(stderr, "flight_research: expected 23 arguments\n"); return 1; }
    cv::setNumThreads(1);
    std::string dir = argv[1], mode = argv[2];
    double threshold = atof(argv[3]), min_response = atof(argv[5]);
    int pw = atoi(argv[4]);
    const bool core = local_video == INPUT_SWEEP_BLOCK || (getenv("VO_CORE") && atoi(getenv("VO_CORE"))==1);
    if (getenv("VO_METRICS_ONLY")) metrics_only=atoi(getenv("VO_METRICS_ONLY"))!=0;
    int use_masked = getenv("VO_PHASE_MASKED") && atoi(getenv("VO_PHASE_MASKED"))==1;
    double masked_overlap = getenv("VO_PHASE_MIN_OVERLAP") ? atof(getenv("VO_PHASE_MIN_OVERLAP")) : 0.5;
    double masked_crop = getenv("VO_PHASE_MIN_CROP") ? atof(getenv("VO_PHASE_MIN_CROP")) : 0.2;
    double masked_psr = getenv("VO_PHASE_MIN_PSR") ? atof(getenv("VO_PHASE_MIN_PSR")) : (pw>=128 ? 60 : 40);
    MaskedPhaseState masked;
    masked_phase_init(masked,pw,min_response,masked_overlap,masked_crop,masked_psr);
    masked.imu_axes = ImuAxes::BodyFRD;
    tracker_params()->imu_axes = ImuAxes::BodyFRD;
    int use_r = atoi(argv[6]), use_p = atoi(argv[7]), use_y = atoi(argv[8]);
    double sr = atof(argv[9]), sp = atof(argv[10]), sy = atof(argv[11]);
    double hfov = atof(argv[12]), h0 = atof(argv[13]);
    int stop = atoi(argv[14]);
    double acc_tol = atof(argv[15]), gyro_tol = atof(argv[16]);
    features_params()->detect_w = atoi(argv[17]);
    features_params()->min_eig = atof(argv[18]);
    tracker_params()->rot_max_deg = atof(argv[19]);
    tracker_params()->heading_imu = atoi(argv[20]);
    tracker_params()->fill_async = 0;
    tracker_params()->auto_tune = atoi(argv[21]);
    const char *tilt_ms = getenv("VO_TILT_FILTER_MS");
    if (tilt_ms && tracker_option("tilt-filter-ms", tilt_ms) != 1) return 1;
    if (core) {
        const char *auto_response = getenv("VO_PHASE_RESPONSE_AUTO");
        if (auto_response && tracker_option("phase-response-auto", auto_response) != 1) return 1;
        if (stop) { fprintf(stderr,"VO core: stillness gate is available only in comparison mode\n"); return 1; }
        TrackerParams *tp=tracker_params();
        tp->algorithm=mode=="phase"?VO_PHASE:mode=="height"?VO_HEIGHT:VO_KLT;
        tp->height_threshold=threshold; tp->phase_width=pw; tp->phase_response=min_response;
        tp->phase_overlap=masked_overlap; tp->phase_crop=masked_crop; tp->phase_psr=masked_psr;
        tp->low_algorithm=std::string(argv[22])=="phase"?VO_PHASE:VO_KLT;
        tp->high_algorithm=std::string(argv[23])=="phase"?VO_PHASE:VO_KLT;
        tracker_reset();
    }
    std::ifstream meta(dir + "/meta.csv");
    FILE *out = fd>=0 ? tmpfile() : fopen((dir + "/result.csv").c_str(), "w");
    if ((fd<0 && !meta) || !out) return 2;
    const char *header = "index,t,height,algorithm,status,dx,dy,klt_dx,klt_dy,phase_dx,phase_dy,response,inliers,ms,x_px,y_px,x_m,y_m,imu,stationary,klt_ms,phase_ms,klt_status,masked_dx,masked_dy,masked_response,masked_overlap,masked_crop,masked_psr,masked_ms,masked_ref_yaw,masked_status,raw_camera_dx,raw_camera_dy,min_response,min_overlap,min_crop,min_psr\n";
#ifndef RESEARCH_BOARD
    const bool sweep = local_video == INPUT_SWEEP_BLOCK;
    // В пакетном режиме stdin/stdout передают только размер блока и подтверждение.
    const auto close_block = [](FILE *file) { fclose(file); };
    std::unique_ptr<FILE, decltype(close_block)> block(
        sweep ? fopen((dir+"/../frames.gray").c_str(),"rb") : nullptr, close_block);
    if (sweep && (!block || setvbuf(block.get(), nullptr, _IONBF, 0))) return 2;
    int left_in_block=0;
    BoardTiming budget;
    if (sweep) header = "t,status,x_m,y_m,pc_ms,board_ms,lat_ms,phase_response,phase_min_response\n";
#endif
    if (fd>=0) send_block(fd,header,strlen(header)); else fputs(header,out);
    std::string line;
    std::getline(meta, line);
    cv::Mat prev, window;
    double last_x = 0, last_y = 0, x = 0, y = 0, xm = 0, ym = 0;
    TiltFilter comparison_tilt; ///< Углы для экспериментальных фазовых методов вне общего трекера.
    double acceleration_error = 0, acceleration_time = NAN; ///< Отклонение модуля от g, м/с², и время, с.
    double prev_yaw = NAN, yaw = 0;
    int prev_imu = -1;  ///< Смена доступности углов требует новой пары кадров фазы.
    int height_low = -1;  ///< -1 — высоты ещё не было, 0 — верхний диапазон, 1 — нижний.
    int n = 0;
#ifdef RESEARCH_BOARD
    ResearchRve rve;
#endif
    double replay_wall=0, replay_time=0; ///< Начало воспроизведения по записанным часам платы.
    while (fd>=0 ? (recv_block(fd,line,4096)==0 && !line.empty()) : (bool)std::getline(meta, line)) {
        auto v = numbers(line);
        if (v.size() < 12) { fclose(out); return 3; }
        char file[80];
        snprintf(file, sizeof(file), "/%06d.png", ++n);
        cv::Mat gray;
        if (fd>=0) {
            int32_t shape[2];
            if (remote_recv(fd,shape,sizeof(shape)) || shape[0]<32 || shape[0]>1920 || shape[1]<32 || shape[1]>1080) return 17;
            gray.create(shape[1],shape[0],CV_8UC1);
            if (local_video==1) {
                if (fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 18;
            } else if (remote_recv(fd,gray.data,gray.total())) return 18;
#ifndef RESEARCH_BOARD
        } else if (sweep) {
            if (!left_in_block) {
                left_in_block=getchar();
                if (left_in_block<=0 || fseek(block.get(),0,SEEK_SET)) return 18;
            }
            gray.create(height,width,CV_8UC1);
            if (fread(gray.data,1,gray.total(),block.get())!=gray.total()) return 18;
            if (!--left_in_block) { putchar(1); fflush(stdout); }
#endif
        } else if (local_video==3) {
            gray.create(height,width,CV_8UC1);
            if (fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 18;
        } else gray = cv::imread(dir + file, cv::IMREAD_GRAYSCALE);
        if (gray.empty()) { fclose(out); return 4; }
        if (local_video==1 || local_video==2) {
            double now=cv::getTickCount()/cv::getTickFrequency();
            if (n==1) { replay_wall=now; replay_time=v[0]; }
            double delay=v[0]-replay_time-(now-replay_wall);
            if (delay>0) usleep((useconds_t)(std::min(delay,10.)*1000000));
        }
        double begin = cv::getTickCount(), f = gray.cols / (2 * tan(hfov * CV_PI / 360));
        tracker_set_focal(f);
        ImuSample imu = {};
        if (std::isfinite(v[2])) {
            double a = sy * v[2] * CV_PI / 180;
            if (std::isfinite(prev_yaw)) yaw += std::remainder(a - prev_yaw, 2 * CV_PI);
            prev_yaw = a;
        }
        if ((use_r || use_p || use_y) && (!use_r || std::isfinite(v[1])) &&
            (!use_p || std::isfinite(v[3])) && (!use_y || std::isfinite(v[2])))
            imu = {1, use_r ? sr*v[1]*CV_PI/180 : 0, use_p ? sp*v[3]*CV_PI/180 : 0, use_y ? yaw : 0};
        int slot = -1;
#ifdef RESEARCH_BOARD
        if (!rve.full) {
            rve_lk_set_min_eig(40);
            rve.full = rve_lk_open(gray.cols,gray.rows);
            rve.small = rve_lk_open(gray.cols/6,gray.rows/6);
            if (!rve.full || !rve.small) return 19;
            tracker_use_rve(rve.full,rve.small);
        }
        slot = tracker_next_slot();
        cv::Mat dst = rve_lk_slot_mat(rve.full,slot);
        if (dst.empty() || !rve_lk_slot_begin_write(rve.full,slot)) return 19;
        gray.copyTo(dst);
        if (!rve_lk_slot_written(rve.full,slot)) return 19;
        gray = rve_lk_slot_mat(rve.full,slot);
#endif
        if (core) {
            double h=std::isfinite(v[4]) && v[4]+h0>0 ? v[4]+h0 : NAN;
#ifndef RESEARCH_BOARD
            if (sweep && !budget.accepts(v[0]*1000, 4)) {
                fprintf(out,"%.9f,DROP,%.6f,%.6f,0,0,0,,\n",v[0],xm,ym);
                continue;
            }
#endif
            tracker_update(gray,slot,v[0],imu.valid?&imu:NULL,h);
            const TrackerState *s=tracker_state();
            double dx=s->X-last_x, dy=s->Y-last_y;
            last_x=s->X; last_y=s->Y;
            if (std::isfinite(h)) { xm+=dx*h/f; ym+=dy*h/f; }
            bool phase=s->algorithm==VO_PHASE;
            const char *status=s->no_height?"NO_HEIGHT":s->initialized?"INIT":
                               s->mode==TM_OK?"OK":s->mode==TM_PRED?"PRED":"LOST";
            double ms=(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
#ifndef RESEARCH_BOARD
            if (sweep) {
                const double cost = board_tracker_ms(budget.processed,phase,imu.valid,width,height,pw);
                const double latency = budget.finish(v[0]*1000,cost+4.0);
                fprintf(out,"%.9f,%s,%.6f,%.6f,%.4f,%.4f,%.4f,%.6f,%.6f\n",v[0],status,xm,ym,ms,cost,latency,
                        std::isfinite(s->phase_min_response)?s->phase.response:NAN,s->phase_min_response);
                continue;
            }
#endif
            const PhaseInfo &q=s->phase;
            // Не вычислявшийся метод обозначаем NaN / OFF, а не ложным нулевым сдвигом.
            char row[2048];
            snprintf(row,sizeof(row),"%d,%.6f,%.5f,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.3f,%.5f,%.5f,%.5f,%.5f,%d,0,%.3f,%.3f,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.5f,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
                n-1,v[0],h,phase?"masked":"klt",status,dx,dy,phase?NAN:dx,phase?NAN:dy,
                phase?dx:NAN,phase?dy:NAN,phase?q.response:NAN,s->m.inliers,ms,s->X,s->Y,
                std::isfinite(h)?xm:NAN,std::isfinite(h)?ym:NAN,s->imu,phase?NAN:ms,phase?q.ms:NAN,
                phase?"OFF":status,phase?dx:NAN,phase?dy:NAN,phase?q.response:NAN,
                phase?q.overlap:NAN,phase?q.crop:NAN,phase?q.psr:NAN,phase?q.ms:NAN,q.reference_yaw,
                phase?status:"OFF",-q.dx,-q.dy,min_response,masked_overlap,masked_crop,masked_psr);
            int code=emit_result(dir,fd,metrics_only,local_video,n,gray,row,ms,out);
            if (code) { fclose(out); return code; }
            continue;
        }
        tracker_update(gray, slot, v[0], imu.valid ? &imu : NULL);
        imu = comparison_tilt.update(imu, v[0], tracker_params()->tilt_filter_ms);
        double phase_begin = cv::getTickCount();
        double klt_ms = (phase_begin-begin)*1000/cv::getTickFrequency();
        const TrackerState *s = tracker_state();
        double kx = s->X-last_x, ky = s->Y-last_y;
        last_x = s->X; last_y = s->Y;
        // Фаза сравнивает соседние кадры. Выравнивание по углам даёт ту же геометрию лучей, что и IMU трекера.
        cv::Mat aligned = gray;
        if (imu.valid) {
            double cy=cos(imu.yaw), yy=sin(imu.yaw);
            cv::Matx33d K(f,0,gray.cols/2.0, 0,f,gray.rows/2.0, 0,0,1);
            cv::Matx33d R = cv::Matx33d(cy,-yy,0,yy,cy,0,0,0,1) *
                camera_tilt(imu.roll,imu.pitch,ImuAxes::BodyFRD);
            aligned.release();
            cv::warpPerspective(gray, aligned, cv::Mat(K*R*K.inv()), gray.size());
        }
        cv::Mat small;
        cv::resize(aligned, small, cv::Size(pw, cvRound(gray.rows*(double)pw/gray.cols)), 0,0,cv::INTER_AREA);
        small.convertTo(small, CV_32F);
        double response = 0;
        cv::Point2d delta(0,0);
        bool phase_ready = !prev.empty() && prev_imu == imu.valid;
        if (phase_ready) {
            if (window.empty()) cv::createHanningWindow(window, small.size(), CV_32F);
            delta = cv::phaseCorrelate(prev.clone(), small.clone(), window, &response) * ((double)gray.cols/pw);
        }
        small.copyTo(prev);
        prev_imu = imu.valid;
        double phase_ms = (cv::getTickCount()-phase_begin)*1000/cv::getTickFrequency();
        MaskedPhaseResult masked_result;
        double controller_yaw = use_y && std::isfinite(v[2]) ? sy*v[2]*CV_PI/180 : 0;
        double masked_ms = masked_phase_update(masked,gray,f,imu.valid,imu.roll,imu.pitch,controller_yaw,masked_result,!metrics_only);
        double h = std::isfinite(v[4]) ? v[4]+h0 : NAN;
        if (h <= 0) h = NAN;
        if (mode == "height" && std::isfinite(h)) {
            // Внутри зоны сохраняем диапазон, чтобы шум высоты не переключал алгоритм каждый кадр.
            if (height_low < 0) height_low = h < threshold;
            else if (h < threshold - HEIGHT_HYSTERESIS_M) height_low = 1;
            else if (h > threshold + HEIGHT_HYSTERESIS_M) height_low = 0;
        }
        bool phase = mode == "phase" || (mode == "height" &&
            std::string(argv[height_low == 1 ? 22 : 23]) == "phase");
        const char *masked_status = !masked_result.ready ? "INIT" : masked_result.accepted ? "OK" : "LOST";
        const char *algorithm = phase ? (use_masked ? "masked" : "phase") : "klt";
        const char *status = n == 1 ? "INIT" : phase ?
            (use_masked ? masked_status : (phase_ready && response >= min_response ? "OK" : "LOST")) :
            (s->mode == TM_OK ? "OK" : s->mode == TM_PRED ? "PRED" : "LOST");
        if (mode == "height" && !std::isfinite(h)) status = "NO_HEIGHT";
        // Обе фазы возвращают сдвиг текстуры; знак движения камеры общий со старым методом.
        double heading = imu.valid && use_y ? 0 : s->psi;
        double px = -(cos(heading)*delta.x-sin(heading)*delta.y);
        double py = -(sin(heading)*delta.x+cos(heading)*delta.y);
        double masked_heading = imu.valid && use_y ? masked_result.reference_yaw : s->psi;
        double mx = -(cos(masked_heading)*masked_result.delta.x-sin(masked_heading)*masked_result.delta.y);
        double my = -(sin(masked_heading)*masked_result.delta.x+cos(masked_heading)*masked_result.delta.y);
        double selected_response = use_masked ? masked_result.response : response;
        cv::Point2d selected_delta = use_masked ? masked_result.delta : delta;
        double dx = phase ? (use_masked ? mx : px) : kx, dy = phase ? (use_masked ? my : py) : ky;
        bool stationary = false;
        if (stop && std::isfinite(v[5]) && std::isfinite(v[6]) && std::isfinite(v[7]) &&
            std::isfinite(v[8]) && std::isfinite(v[9]) && std::isfinite(v[10])) {
            double acc = sqrt(v[5]*v[5]+v[6]*v[6]+v[7]*v[7]);
            double gyr = sqrt(v[8]*v[8]+v[9]*v[9]+v[10]*v[10]);
            // Спокойная IMU бывает и при равномерном полёте: без проверки картинки остановку не объявляем.
            const double deviation = fabs(acc-9.80665);
            const double weight = imu_previous_weight(v[0]-acceleration_time, 20);
            acceleration_error = deviation + weight*(acceleration_error-deviation);
            acceleration_time = v[0];
            stationary = deviation<acc_tol && acceleration_error<acc_tol && gyr<gyro_tol &&
                         selected_response>=min_response && cv::norm(selected_delta)<0.5;
        } else {
            acceleration_time = NAN;
        }
        if (n == 1 || std::string(status)=="LOST" || std::string(status)=="NO_HEIGHT" || stationary) dx=dy=0;
        if (stationary) status = "STILL";
        x += dx; y += dy;
        if (std::isfinite(h) && h>0) { xm += dx*h/f; ym += dy*h/f; }
        double ms = (cv::getTickCount()-begin)*1000/cv::getTickFrequency();
        // NaN в CSV оставляем для отсутствующей высоты: сервер превращает его в JSON null.
        char row[1024];
        snprintf(row,sizeof(row), "%d,%.6f,%.5f,%s,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.3f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.3f,%.3f,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.5f,%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
            n-1,v[0],h,algorithm,status,dx,dy,kx,ky,px,py,response,s->m.inliers,ms,x,y,
            std::isfinite(h)&&h>0?xm:NAN,std::isfinite(h)&&h>0?ym:NAN,imu.valid,stationary,klt_ms,phase_ms,
            s->mode==TM_OK ? "OK" : s->mode==TM_PRED ? "PRED" : "LOST",mx,my,
            masked_result.response,masked_result.overlap,masked_result.crop,masked_result.psr,masked_ms,masked_result.reference_yaw,masked_status,
            -selected_delta.x,-selected_delta.y,min_response,masked_overlap,masked_crop,masked_psr);
        int code=emit_result(dir,fd,metrics_only,local_video,n,gray,row,ms,out);
        if (code) { fclose(out); return code; }
    }
    fclose(out);
    return n >= 2 ? 0 : 6;
}

/** @brief Локальный расчёт, клиент ПК (--board IP) или сервер платы (--listen).
 * @param argc число аргументов @param argv параметры @return код завершения. */
int main(int argc, char **argv)
{
#ifndef RESEARCH_BOARD
    if (argc==27 && !strcmp(argv[24],"--sweep-block")) {
        int width=atoi(argv[25]), height=atoi(argv[26]);
        if (width<=0 || height<=0 || width>4096 || height>4096) return 1;
        return run_frames(24,argv,-1,1,INPUT_SWEEP_BLOCK,width,height);
    }
#endif
    if (argc==25 && !strcmp(argv[24],"--raw-stdin"))
        return run_frames(24,argv,-1,0,3);
    if (argc==26 && !strcmp(argv[24],"--board-stream"))
        return board_client(argv,argv[25],0,2);
    if (argc==26 && !strcmp(argv[24],"--board-video"))
        return board_client(argv,argv[25],0,1);
    if ((argc==26 || (argc==27 && !strcmp(argv[26],"--metrics-only"))) && !strcmp(argv[24],"--board"))
        return board_client(argv,argv[25],argc==27);
    if (argc==2 && (!strcmp(argv[1],"--listen") || !strcmp(argv[1],"--listen-video") || !strcmp(argv[1],"--listen-raw"))) {
        int fd = remote_accept(RESEARCH_PORT);
        if (fd<0) return 21;
        socket_timeout(fd);
        std::vector<std::string> args(24);
        args[0]="flight_research"; args[1]="-";
        for (int i=2;i<24;i++) if (recv_block(fd,args[i],128)) return 22;
        int metrics_only = 0;
        if (remote_recv(fd,&metrics_only,sizeof(metrics_only)) || metrics_only<0 || metrics_only>1) return 22;
        std::vector<char*> values;
        for (auto &arg:args) values.push_back(arg.data());
#ifdef RESEARCH_BOARD
        if (RK_MPI_SYS_Init()!=0) return 23;
#endif
        int input_mode=!strcmp(argv[1],"--listen-video")?1:!strcmp(argv[1],"--listen-raw")?2:0;
        int code = run_frames(24,values.data(),fd,metrics_only,input_mode);
        close(fd);
#ifdef RESEARCH_BOARD
        RK_MPI_SYS_Exit();
#endif
        return code;
    }
    return run_frames(argc,argv);
}
