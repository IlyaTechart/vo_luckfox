/** @file current.cpp
 * @brief Повтор бортовых tracker_update и MetricTrack на записанных кадрах и датчиках.
 */
#include "tracker.h"

#include "laser_spot.h"
#include "metric_track.h"
#include "board_timing.h"
#include <cmath>
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>

/** @brief Применить используемые рабочим трекером настройки vo.cfg. */
static void configure(const char *path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("vo.cfg");
    std::string line, key, v;
    auto &tracker=*tracker_params();
    while (std::getline(file,line)) {
        std::istringstream tokens(line.substr(0,line.find('#')));
        if (!(tokens>>key>>v)) continue;
        if (tracker_option(key.c_str(),v.c_str())<0) throw std::runtime_error(key);
    }
    tracker.imu_axes=ImuAxes::BodyFRD;
}
static void emit(const MetricResult &r) {
    std::cout<<r.frame<<','<<r.t<<','<<r.x<<','<<r.y<<'\n';
}
int main(int argc,char **argv) {
    if (argc!=5) return 1;
    cv::setNumThreads(1);
    configure(argv[1]);
    double focal=std::stod(argv[4]);
    tracker_reset();
    tracker_set_focal(focal);
    MetricTrack metric(focal);
    BoardTiming budget;
    std::vector<M01Reading> observations;
    std::ifstream laser_file(argv[3]),meta(argv[2]);
    M01Reading sample;
    while (laser_file>>sample.t>>sample.mm>>sample.session>>sample.seq) observations.push_back(sample);
    size_t cursor=0;
    M01History history{};
    cv::Mat gray(1080,1920,CV_8U);
    int id,epoch,valid_fc;
    double t,roll,pitch,yaw,prep,height;
    std::cout<<std::setprecision(15)<<"id,t,x,y\n";
    while(meta>>id>>t>>roll>>pitch>>yaw>>prep>>height>>epoch>>valid_fc) {
        if (fread(gray.data,1,gray.total(),stdin)!=gray.total()) return 2;
        while(cursor<observations.size() && observations[cursor].t<=t) {
            auto r=observations[cursor++];
            if (history.count && history.samples[history.count-1].session!=r.session) history.count=0;
            if(history.count==M01_HISTORY_SIZE) {
                std::move(history.samples+1,history.samples+history.count,history.samples);
                history.count--;
            }
            history.samples[history.count++]=r;
        }
        if(!budget.accepts(t*1000,4)) continue;
        ImuSample imu{1,roll*CV_PI/180,pitch*CV_PI/180,yaw*CV_PI/180};
        double range=m01_recent_scale(&history,t);
        tracker_update(gray,-1,t,&imu,std::isfinite(range)?range:height,m01_spot(gray));
        auto &s=*tracker_state();
        budget.finish(t*1000,prep+board_tracker_ms(budget.processed,s.algorithm==VO_PHASE,true,1920,1080,64));
        metric.update({id,s.mode,t,s.X,s.Y,valid_fc?height:NAN,(unsigned)epoch,s.mode!=TM_LOST && !s.no_height,!!s.initialized,t,metric_beam_down(imu.roll,imu.pitch)},history,emit);
    }
    metric.finish(emit);
    return meta.eof() && getchar()==EOF && std::cout.good()?0:3;
}
