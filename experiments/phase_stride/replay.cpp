/** @file replay.cpp
 * @brief Повтор орто-ФК IMX290 на ПК. Читает полные Y-кадры из stdin и журнал экспозиций из файла.
 */
#include "tracker.h"
#include "phase_masked.h"
#include "ortho.h"
#include "laser_spot.h"
#include "capture_id.h"
#include "metric_track.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>

/** @brief Сохранить окончательное метрическое решение. @param r Шаг трекера. */
static void emit(const MetricResult &r)
{
    printf("%d,%.9f,%.8f,%.8f,%.8f,%d,%.5f,%s\n",
           r.frame,r.t,r.x,r.y,r.dist,r.mode,r.h,r.reason);
}

/** @brief Запустить ФК с собственными опорами на выбранных экспозициях.
 * @param argc Число аргументов. @param argv Конфигурация полёта, метаданные, дальномер, шаг.
 * @return Ноль при полном совпадении числа кадров и меток.
 */
int main(int argc, char **argv)
{
    if (argc != 5) return 1;
    const int stride = atoi(argv[4]);
    std::ifstream cfg(argv[1]), laser(argv[3]);
    FILE *meta = fopen(argv[2],"r");
    if (stride < 1 || !cfg || !meta || !laser) return 2;
    cv::setNumThreads(1);
    double hfov = NAN;
    bool ortho = false;
    for (std::string line, key, value; std::getline(cfg,line);) {
        std::istringstream tokens(line.substr(0,line.find('#')));
        if (!(tokens >> key >> value)) continue;
        if (tracker_option(key.c_str(),value.c_str()) < 0) return 3;
        if (key == "-phase-ortho") ortho = value == "1";
        if (key == "-klt-lens-imx290" && !klt_lens_parse(value.c_str(),phase_ortho_lens)) return 3;
        if (key == "-cam-hfov-imx290") hfov = std::stod(value);
    }
    if (!ortho || phase_ortho_lens.fx <= 0 || !(hfov > 0 && hfov < 180)) return 3;
    const double focal = 960 / tan(hfov*CV_PI/360);
    tracker_params()->imu_axes = ImuAxes::BodyFRD;
    tracker_reset();
    tracker_set_focal(focal);
    MetricTrack metric(focal,false,true);
    M01Reading reading{};
    M01History history{};
    auto read_laser = [&]() { return bool(laser >> reading.t >> reading.mm >> reading.session >> reading.seq); };
    bool has_laser = read_laser();
    if (!has_laser) return 4;
    cv::Mat gray(1080,1920,CV_8UC1), small;
    const auto size = phase_source_size(gray.size(),tracker_params()->phase_width);
    int ordinal, id, valid, epoch, count = 0;
    double t, roll, pitch, yaw, height, tilt_t, continuous_yaw = NAN;
    puts("frame,t,x,y,dist,mode,h,reason");
    while (fscanf(meta,"%d%d%lf%d%lf%lf%lf%lf%d%lf",&ordinal,&id,&t,&valid,
                  &roll,&pitch,&yaw,&height,&epoch,&tilt_t) == 10) {
        if (ordinal != count++) return 5;
        // Отбор делает и FFmpeg, поэтому stdin содержит лишь выбранные экспозиции.
        if (ordinal % stride) continue;
        if (fread(gray.data,1,gray.total(),stdin) != gray.total()) return 6;
        while (has_laser && reading.t <= t) {
            if (history.count && history.samples[history.count-1].session != reading.session) history.count = 0;
            if (history.count == M01_HISTORY_SIZE) {
                std::move(history.samples+1,history.samples+history.count,history.samples);
                --history.count;
            }
            history.samples[history.count++] = reading;
            has_laser = read_laser();
        }
        const double rad = CV_PI/180;
        if (valid) continuous_yaw = std::isfinite(continuous_yaw)
            ? continuous_yaw + std::remainder(yaw-continuous_yaw,360.) : yaw;
        ImuSample imu{valid,roll*rad,pitch*rad,continuous_yaw*rad};
        trace_set_capture(id);
        cv::resize(gray,small,size,0,0,cv::INTER_AREA);
        phase_update_prepared(small,gray.size(),t,valid ? &imu : nullptr,m01_spot(gray));
        const auto &s = *tracker_state();
        metric.update({id,s.mode,t,s.X,s.Y,height,(unsigned)epoch,s.mode != TM_LOST && !s.no_height,
                       !!s.initialized,tilt_t,metric_beam_down(roll*rad,pitch*rad)},history,emit);
    }
    metric.finish(emit);
    return count && feof(meta) && fgetc(stdin)==EOF && !ferror(stdin) && fflush(stdout)==0 ? 0 : 7;
}
