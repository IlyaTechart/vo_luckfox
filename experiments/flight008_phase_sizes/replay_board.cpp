/** @file replay_board.cpp
 * @brief Покадровый прогон бортовых tracker_update и MetricTrack на RV1106, без доступа к GPS.
 */
#include "tracker.h"
#include "laser_spot.h"
#include "metric_track.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <optional>

/** @brief Записать окончательный результат интервала после выбора источника высоты. */
static void emit(const MetricResult &r)
{
    printf("%d,%.9f,%.9f,%.9f,%.9f,%d,%s\n",r.frame,r.t,r.x,r.y,r.dist,r.mode,r.src);
}

/** @brief Сохранить кадр NV12 со штатными пометками трекера.
 * @param[out] file Выходной поток. @param[in] gray Полный кадр до нанесения пометок.
 * @return true при записи обеих плоскостей. */
static bool preview_frame(FILE *file, const cv::Mat &gray)
{
    Overlay ov;
    ov.scale = 0.5f;
    cv::resize(gray, ov.y, cv::Size(960,540), 0, 0, cv::INTER_AREA);
    ov.uv = cv::Mat(270,480,CV_8UC2,cv::Scalar(128,128));
    ov.y.rowRange(0,5 * ov_line_height(960)).setTo(16);
    tracker_snapshot();
    tracker_draw(ov);
    tracker_text(ov,0);
    return fwrite(ov.y.data,1,ov.y.total(),file)==ov.y.total() &&
           fwrite(ov.uv.data,2,ov.uv.total(),file)==ov.uv.total();
}

/** @brief Читает заранее полученную копию RGA и метаданные. Аргумент --cpu-y переключает ввод на яркость Full HD из stdin;
 * следующий необязательный аргумент — путь для первых 180 кадров NV12 с отладкой.
 * @return Ноль после проверки согласованности длины обоих потоков. */
int main(int argc,char **argv)
{
    const bool cpu = argc >= 3 && std::string(argv[2]) == "--cpu-y";
    if (argc != 2 && !(cpu && argc <= 4)) return 1;
    FILE *preview = argc == 4 ? fopen(argv[3],"wb") : nullptr;
    if (argc == 4 && !preview) return 1;
    int shown = 0;
    int width=atoi(argv[1]);
    if (width!=64 && width!=128) return 1;
    cv::setNumThreads(1);
    std::ifstream cfg("vo.cfg");
    if (!cfg) return 2;
    double hfov=NAN;
    for (std::string line,key,value;std::getline(cfg,line);) {
        std::istringstream tokens(line.substr(0,line.find('#')));
        if (!(tokens>>key>>value)) continue;
        if (tracker_option(key.c_str(),value.c_str())<0) return 3;
        if (key=="-cam-hfov") hfov=std::stod(value);
    }
    if (!(hfov>0 && hfov<180)) return 4;
    double focal=960/tan(hfov*CV_PI/360);
    tracker_params()->phase_width=width;
    tracker_params()->imu_axes=ImuAxes::BodyFRD;
    tracker_reset(); tracker_set_focal(focal);
#ifdef VO_USE_CCORR
    constexpr bool predict_loss = true;
#else
    constexpr bool predict_loss = false;
#endif
    std::optional<MetricTrack> metric(std::in_place,focal,predict_loss);
    FILE *meta=fopen("meta.txt","r");
    FILE *images=cpu ? stdin : fopen(("copy"+std::to_string(width)+".bin").c_str(),"rb");
    FILE *times=fopen(("time"+std::to_string(width)+".csv").c_str(),"w");
    if (!meta || !images || !times) return 5;
    std::vector<M01Reading> laser;
    M01Reading r{};
    std::ifstream samples("laser.txt");
    while (samples>>r.t>>r.mm>>r.session>>r.seq) laser.push_back(r);
    if (laser.empty()) return 6;
    M01History history{};
    size_t cursor=0;
    // Фазовый путь использует размеры исходника и готовые пиксели RGA.
    // Координаты пятна вычислены на полном изображении при подготовке копии.
    cv::Mat gray(1080,1920,CV_8U), small;
    if (!cpu) small.create(width*9/16,width,CV_8U);
    int id,enabled,valid,epoch,prev=-1;
    double t,roll,pitch,yaw,height,acc_yaw=NAN;
    puts("id,t,x,y,dist,mode,height_source");
    fputs("id,tracker_ms,accepted,initialized\n",times);
    while (fscanf(meta,"%d%lf%d%d%lf%lf%lf%lf%d",&id,&t,&enabled,&valid,&roll,&pitch,&yaw,&height,&epoch)==9) {
        cv::Rect spot;
        if (cpu) {
            if (fread(gray.data,gray.total(),1,images)!=1) return 7;
            spot=m01_spot(gray);
        } else {
            int rect[4];
            if (fread(rect,sizeof(rect),1,images)!=1 || fread(small.data,small.total(),1,images)!=1) return 7;
            spot=cv::Rect(rect[0],rect[1],rect[2],rect[3]);
        }
        if (!enabled) continue;
        if (prev>=0 && id!=prev+1) {
            metric->finish(emit); metric.emplace(focal,predict_loss); tracker_reset(); acc_yaw=NAN;
        }
        prev=id;
        while (cursor<laser.size() && laser[cursor].t<=t) {
            r=laser[cursor++];
            if (history.count && r.session!=history.samples[history.count-1].session) history.count=0;
            if (history.count==M01_HISTORY_SIZE) {
                std::move(history.samples+1,history.samples+history.count,history.samples);
                --history.count;
            }
            history.samples[history.count++]=r;
        }
        if (valid) acc_yaw=std::isfinite(acc_yaw)?acc_yaw+std::remainder(yaw-acc_yaw,360.):yaw;
        ImuSample imu{valid,roll*CV_PI/180,pitch*CV_PI/180,acc_yaw*CV_PI/180};
        auto start=cv::getTickCount();
        tracker_update(gray,-1,t,valid?&imu:nullptr,NAN,spot,small);
        double ms=(cv::getTickCount()-start)*1e3/cv::getTickFrequency();
        if (preview && shown++ < 180 && !preview_frame(preview,gray)) return 8;
        const auto &s=*tracker_state();
        fprintf(times,"%d,%.4f,%d,%d\n",id,ms,s.ok,s.initialized);
        metric->update({id,s.mode,t,s.X,s.Y,height,(unsigned)epoch,s.mode!=TM_LOST&&!s.no_height,!!s.initialized,t,valid ? metric_beam_down(imu.roll,imu.pitch) : NAN},history,emit);
    }
    metric->finish(emit);
    if (preview && fclose(preview)!=0) return 8;
    return feof(meta) && fgetc(images)==EOF && !ferror(images) && fclose(times)==0 && fflush(stdout)==0 ? 0:8;
}
