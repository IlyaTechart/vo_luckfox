/** @file main.cpp
 * @brief Покадровый адаптер орто-ФК для стенда. Запускается через run.py из каталога прогона.
 * В режиме SITL из camera.csv используются только номер и время. Углы приходят по FC03.
 */
#include "tracker.h"
#include "ortho.h"
#include "phase_masked.h"
#include "phase_pyramid.h"
#include "phase_heading.h"
#include "external_nav/odometry.h"
#include "flight_controller/fc_client.h"
#include <algorithm>
#include <arpa/inet.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <unistd.h>

static constexpr double base=1000.; ///< Начало шкалы Zero, с. Та же константа в мосте.
static BodyDelta batch{}; ///< Подтверждённые шаги ожидают единой выдачи после ответа лазера.
static FILE *frames; ///< Результат с метками самих экспозиций.
struct Capture {
    int frame; ///< Номер кадра.
    double roll,pitch,yaw,psi,rotation,response; ///< Углы в радианах и отклик ФК.
    double px,py; ///< Положение в сетке трекера до пересчёта в метры.
};
static std::deque<Capture> pending; ///< Метаданные до получения правой границы интервала.

/** @brief Соединяет результат дальномера с той же экспозицией.
 * @param r Итог одного шага метрического трекера. */
static void collect(const MetricResult &r)
{
    if (pending.empty() || pending.front().frame!=r.frame) std::abort();
    const auto a=pending.front();
    pending.pop_front();
    body_delta_add(batch,r);
    const char *mode=r.mode==TM_OK?"OK":r.mode==TM_PRED?"PRED":"LOST";
    fprintf(frames,"%d,%.9f,%s,%.8f,%.8f,%.6f,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%s,%.6f,%.6f,%.6g,%.6g\n",
            r.frame,r.t-base,mode,r.x,r.y,r.h,a.roll,a.pitch,a.yaw,a.psi,a.rotation,
            a.response,r.reason,a.px,a.py,r.step_x,r.step_y);
}

/** @brief Настраивает штатный трекер по файлу из проверенной копии.
 * @param path Конфигурация VO. @param[out] h0 Высота установки. @return Фокус либо ноль при ошибке. */
static double configure(const char *path,double &h0)
{
    std::ifstream f(path);
    double hfov=0;
    bool ortho=false;
    std::string camera,lens;
    for (std::string line,key,val; std::getline(f,line);) {
        std::istringstream s(line.substr(0,line.find('#')));
        if (!(s>>key>>val)) continue;
        if (tracker_option(key.c_str(),val.c_str())<0) return 0;
        if (key=="-camera") camera=val;
        if (key=="-klt-lens-imx290") lens=val;
        if (key=="-cam-hfov-imx290") hfov=std::stod(val);
        if (key=="-track-h0") h0=std::stod(val);
        if (key=="-phase-ortho") ortho=val=="1";
    }
    if (camera!="imx290" || !ortho || !(hfov>0 && hfov<180) ||
        !klt_lens_parse(lens.c_str(),phase_ortho_lens) || phase_ortho_lens.fx<=0 ||
        phase_source_size({1920,1080},tracker_params()->phase_width)!=cv::Size(128,72)) return 0;
    const double focal=960./std::tan(hfov*CV_PI/360.);
    tracker_params()->imu_axes=ImuAxes::BodyFRD;
    tracker_reset();
    tracker_set_focal(focal);
    return focal;
}

/** @brief Читает очередную строку CSV с числовыми полями.
 * @param f Вход без кавычек. @param[out] v Считанные поля. @return Число успешно прочитанных строк (0 или 1). */
static bool row(std::ifstream &f,std::string &v)
{
    if (!std::getline(f,v)) return false;
    std::replace(v.begin(),v.end(),',',' ');
    return true;
}

/** @brief Извлекает из кэша яркость, центр и маску пятна до расчёта ориентации.
 * @param f Y12P. @param i Индекс в исходном файле. @param[out] small Малая копия.
 * @param[out] patch Центр 1920×1080. @param[out] spot Маска. @return Целостность и порядок пакета. */
static bool load(FILE *f,unsigned i,cv::Mat &small,cv::Mat &patch,cv::Rect &spot)
{
    uint32_t h[6];
    if (fread(h,sizeof(h),1,f)!=1) return false;
    for (auto &v:h) v=ntohl(v);
    if (h[0]!=0x59313250 || h[1]!=i || h[2]>1920 || h[3]>1080 ||
        h[4]>1920-h[2] || h[5]>1080-h[3]) return false;
    spot=cv::Rect(h[2],h[3],h[4],h[5]);
    return fread(small.data,small.total(),1,f)==1 && fread(patch.data,patch.total(),1,f)==1;
}

/** @brief Обработка записанных экспозиций, в совместном режиме барьер на каждом кадре.
 * @param argc Размер аргументов. @param argv Конфигурация, кэш, PTY или control, границы и модель высоты.
 * @return 0 при корректном завершении. */
int main(int argc,char **argv)
{
    if (argc!=7) return 2;
    cv::setNumThreads(1);
    double h0=.3;
    const double focal=configure(argv[1],h0);
    FILE *input=fopen(argv[2],"rb");
    const bool live=strcmp(argv[3],"control")!=0;
    const double from=std::stod(argv[4]),to=std::stod(argv[5]);
    const bool legacy=!strcmp(argv[6],"legacy");
    if ((legacy && live) || (!legacy && strcmp(argv[6],"verified") && strcmp(argv[6],"absolute"))) return 2;
    const auto model=legacy ? MetricTrack::LEGACY_JC02 :
                    !strcmp(argv[6],"verified") ? MetricTrack::VERIFIED : MetricTrack::GRF_ABSOLUTE;
    std::ifstream camera("camera.csv"),laser("laser.csv"),gyro("gyro.csv");
    frames=fopen("frames.csv","wx");
    FILE *delta=fopen("delta.csv","wx"),*status=fopen("sync.csv","wx");
    if (!focal || !input || !camera || !laser || !gyro || !frames || !delta || !status) return 3;
    fprintf(frames,"frame,t,mode,x,y,h,roll,pitch,yaw,psi,rotation,response,reason,px,py,step_x,step_y\n");
    fprintf(delta,"t,dt,forward,right,down,confidence,sent,rx,ry,rz,release_t,frame\n");
    fprintf(status,"t,sync,epoch,flags,alignment,att_age,gyro_n,pose,has_laser\n");
    if (live) {
        if (strncmp(argv[3],"/dev/pts/",9) || !getenv("VO_NO_LIVE") ||
            fc_start(argv[3],115200,1,1,"uart")!=0) return 4;
        atexit(fc_stop);
    }
    std::string line;
    row(camera,line); row(gyro,line); row(laser,line);
    MetricTrack metric(focal,false,true,MetricTrack::PHASE,model);
    PhaseHeading heading{};
    M01History history{};
    M01Reading next{};
    auto read_range=[&]() {
        if (!row(laser,line)) return false;
        std::istringstream s(line);
        if (!(s>>next.t>>next.mm>>next.session>>next.seq)) std::abort();
        return true;
    };
    bool have=read_range();
    std::deque<PhaseGyro> archive;
    if (!live) while (row(gyro,line)) {
        PhaseGyro g{};
        if (sscanf(line.c_str(),"%lf%lf%lf",&g.t,&g.y,&g.z)!=3) return 5;
        g.t+=base;
        archive.push_back(g);
    }
    cv::Mat small(72,128,CV_8UC1),patch(PHASE_PATCH.size(),CV_8UC1);
    cv::Rect spot;
    double yaw=NAN;
    unsigned ordinal=0,used=0;
    if (live) { puts("READY"); fflush(stdout); }
    while (row(camera,line)) {
        int id;
        double t,roll,pitch,course,height;
        unsigned epoch;
        if (sscanf(line.c_str(),"%d%lf%lf%lf%lf%lf%u",&id,&t,&roll,&pitch,&course,&height,&epoch)!=7) return 6;
        const unsigned index=ordinal++;
        if (t<from) continue;
        if (t>to) break;
        if (!used && fseeko(input,off_t(index)*(24+small.total()+patch.total()),SEEK_SET)) return 7;
        if (!load(input,index,small,patch,spot)) return 8;
        ++used;
        const double stamp=t+base;
        int allow=0;
        MavState m{};
        if (live) {
            // Управляющий процесс выдаёт кадр только после поступления пакетов с этой меткой.
            int requested;
            if (scanf("%d%d",&requested,&allow)!=2 || requested!=id) return 9;
            fc_frame(&m,stamp);
            height=metric_fc_height(stamp,m.t_pos,m.sync_valid && (m.pos_alignment==1 ||
                                    m.pos_alignment==2),m.alt_rel,h0);
            roll=m.roll; pitch=m.pitch; course=m.yaw; epoch=m.sync_epoch;
        } else {
            // Только оценка кандидатов в контрольном повторе. Передатчик физически отсутствует.
            m.roll=roll; m.pitch=pitch; m.yaw=course; m.sync_epoch=epoch;
            m.t_att=m.t_ekf=m.att_used_boot_s=stamp;
            m.sync_valid=m.att_alignment=m.ekf_flags=1;
        }
        const bool valid=m.t_att>0 && std::isfinite(roll+pitch+course) &&
                         (m.sync_valid || (stamp>=m.t_att && stamp-m.t_att<.2));
        if (valid) yaw=std::isfinite(yaw)?yaw+std::remainder(course-yaw,2*CV_PI):course;
        ImuSample imu{valid,roll,pitch,yaw,epoch};
        phase_update_prepared(small,{1920,1080},stamp,valid ? &imu : nullptr,spot,patch);
        const double boot=stamp+m.sync_offset;
        PhaseGyro samples[32];
        int count=0;
        const bool aligned=valid && m.sync_valid && boot>.1 && boot<4294967.;
        if (aligned && live) {
            const double begin=std::isfinite(heading.t)?std::min(heading.t,boot-.08):boot-.08;
            FcImuSample raw[32];
            count=fc_imu_window(epoch,uint32_t(1000*std::max(boot-.2,begin)),uint32_t(1000*boot),raw,32);
            for (int j=0;j<count;++j) samples[j]={raw[j].ms*.001,raw[j].gyro[1],raw[j].gyro[2]};
        }
        while (!archive.empty() && archive.front().t<=stamp) {
            if (count<32 && archive.front().t>=stamp-.2) samples[count++]=archive.front();
            archive.pop_front();
        }
        auto *params=tracker_params();
        const double rotation=phase_heading_update(heading,boot,epoch,roll,pitch,
            aligned ? course : NAN,samples,count,params->gyro_bias_y,params->gyro_bias_z,height,true);
        while (have && next.t<=t) {
            if (history.count && next.session!=history.samples[history.count-1].session) history.count=0;
            if (history.count==M01_HISTORY_SIZE) {
                std::move(history.samples+1,history.samples+history.count,history.samples);
                --history.count;
            }
            next.t+=base;
            history.samples[history.count++]=next;
            have=read_range();
        }
        const auto &s=*tracker_state();
        MetricPose pose=valid ? body_pose(m,stamp,s.psi-rotation,s.phase.response) : MetricPose{};
        pending.push_back({id,roll,pitch,course,s.psi,rotation,s.phase.response,s.X,s.Y});
        metric.update({id,s.mode,stamp,s.X,s.Y,height,epoch,s.mode!=TM_LOST && !s.no_height,
                        !!s.initialized,m.sync_valid ? stamp : m.t_att,valid ? metric_beam_down(roll,pitch) : NAN,
                        pose,rotation,valid ? roll : NAN,pitch,s.psi,phase_noise_weight(heading.rate_energy,height)},
                       history,collect);
        VisionDeltaPacket p{};
        if (!pose.valid || s.mode!=TM_OK || s.no_height || s.initialized) batch={};
        else if (body_delta_take(batch,p)) {
            const bool sent=live && allow && fc_send_delta(p);
            if (live && allow && !sent) batch={};
            fprintf(delta,"%.9f,%.6f,%.8g,%.8g,%.8g,%.6g,%d,%.8g,%.8g,%.8g,%.9f,%d\n",
                    p.us*1e-6-base,p.dt_us*1e-6,p.position[0],p.position[1],p.position[2],
                    p.confidence,sent,p.angle[0],p.angle[1],p.angle[2],t,id);
        }
        fprintf(status,"%.9f,%d,%u,%u,%d,%.6f,%d,%d,%d\n",t,m.sync_valid,epoch,m.ekf_flags,
                m.att_alignment,boot-m.att_used_boot_s,count,pose.valid,history.count>0);
        if (live) { puts("OK"); fflush(stdout); }
    }
    metric.finish(collect);
    fprintf(stderr,"VO: %u frames\n",used);
    return !used || !pending.empty() || ferror(frames) || ferror(delta) || ferror(status);
}
