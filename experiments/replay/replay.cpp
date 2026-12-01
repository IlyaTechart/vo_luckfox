/** @file replay.cpp
 * @brief Парный прогон штатного tracker_update по сырым серым кадрам и записанной телеметрии.
 */
#include "tracker.h"
#include "feature_grid.h"
#include "laser_spot.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>

/** @brief Прочитать параметры трекера и геометрию из сохранённого vo.cfg.
 * @param[in] path Путь к файлу. @return Горизонтальное поле зрения в градусах, NaN при ошибке.
 */
static double read_config(const char *path)
{
    double hfov = NAN;
    std::ifstream input(path);
    std::string line, key, value;
    while (std::getline(input, line)) {
        std::istringstream tokens(line.substr(0, line.find('#')));
        if (!(tokens >> key >> value) || key.front() != '-') continue;
        if (tracker_option(key.c_str()+1, value.c_str()) < 0) return NAN;
        if (key == "-cam-hfov") hfov = std::stod(value);
#ifdef REPLAY_POLAR
        auto &features = *features_params();
        auto &tracker = *tracker_params();
        if (key == "-fdw") features.detect_w = std::stoi(value);
        else if (key == "-fq") features.quality = std::stof(value);
        else if (key == "-fcq") features.cell_quality = std::stof(value);
        else if (key == "-feig") features.min_eig = std::stof(value);
        else if (key == "-fedge") features.edge_ratio = std::stof(value);
        else if (key == "-rot-max") tracker.rot_max_deg = std::stof(value);
        else if (key == "-min-keep") tracker.min_keep = std::stoi(value);
        else if (key == "-shift-frac") tracker.shift_frac = std::stof(value);
        else if (key == "-fill-async") tracker.fill_async = std::stoi(value);
        else if (key == "-auto-tune") tracker.auto_tune = std::stoi(value);
        else if (key == "-mav-heading") tracker.heading_imu = std::stoi(value);
#endif
    }
    return hfov;
}

/** @brief Подать одинаковые кадры и масштабы на выбранную при сборке версию VO.
 * @param[in] argc Число аргументов. @param[in] argv Файл метаданных и конфигурация полёта.
 * @return 0 при полной обработке обоих входов.
 */
int main(int argc, char **argv)
{
    if (argc != 3) return 1;
    cv::setNumThreads(1);
    double hfov = read_config(argv[2]);
    if (!(hfov > 0 && hfov < 180)) return 2;
    std::ifstream meta(argv[1]);
    cv::Mat gray(1080,1920,CV_8U);
    const double rad = CV_PI/180, focal = gray.cols/(2*tan(hfov*rad/2));
    tracker_reset();
    tracker_set_focal(focal);
    double last_yaw=NAN, yaw=0, px=0, py=0, x=0, y=0;
    bool prev_tracked=false;
    std::string line;
    puts("frame,t,x_m,y_m,yaw_deg,mode,algorithm,ms");
    while (std::getline(meta,line)) {
        int frame;
        double t,roll,pitch,raw_yaw,height,scale;
        if (sscanf(line.c_str(),"%d,%lf,%lf,%lf,%lf,%lf,%lf",&frame,&t,&roll,&pitch,&raw_yaw,&height,&scale)!=7 ||
            fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 3;
        ImuSample imu{};
        if (std::isfinite(raw_yaw+roll+pitch)) {
            if (std::isfinite(last_yaw)) yaw+=std::remainder(raw_yaw-last_yaw,360.);
            last_yaw=raw_yaw;
            imu={1,roll*rad,pitch*rad,yaw*rad};
        }
        auto start=cv::getTickCount();
        tracker_update(gray,-1,t,imu.valid?&imu:nullptr,height,m01_spot(gray));
        const double ms=(cv::getTickCount()-start)*1000./cv::getTickFrequency();
        const TrackerState *s=tracker_state();
        const bool tracked=s->mode!=TM_LOST && !s->no_height;
        if (tracked && prev_tracked && !s->initialized && std::isfinite(scale)) {
            x+=(s->X-px)*scale/focal;
            y+=(py-s->Y)*scale/focal;
        }
        prev_tracked=tracked; px=s->X; py=s->Y;
        printf("%d,%.9f,%.8f,%.8f,%.6f,%s,%s,%.5f\n",frame,t,x,y,s->psi/rad,
               s->initialized?"INIT":tracked?(s->mode==TM_OK?"OK":"PRED"):"LOST",
               s->algorithm==VO_PHASE?"phase":"klt",ms);
    }
#ifdef REPLAY_POLAR
    tracker_stop_fill();
#endif
    return meta.eof() && getchar()==EOF && !ferror(stdin) && fflush(stdout)==0 ? 0 : 4;
}
