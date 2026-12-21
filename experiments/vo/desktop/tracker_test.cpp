/** @file tracker_test.cpp
 * @brief Проверки общего VO без платы: сдвиг, переключение, пропуски, снимки.
 * Запуск: ctest --test-dir desktop/build --output-on-failure.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <opencv2/imgproc.hpp>
#include "tracker.h"
#include "sensor_filter.h"
#include "snaplog.h"
#include "remote.h"
#include "phase_masked.h"

/** @brief Завершить проверку с объяснением, в том числе в сборке Release. */
static void check(bool ok,const char *message)
{
    if (!ok) { fprintf(stderr,"FAIL: %s\n",message); exit(1); }
}

/** @brief Получить кадр с известным сдвигом текстуры вправо. */
static cv::Mat shifted(const cv::Mat &base,double x)
{
    cv::Mat result;
    cv::warpAffine(base,result,cv::Mat(cv::Matx23d(1,0,x,0,1,0)),base.size(),cv::INTER_LINEAR,cv::BORDER_REFLECT);
    return result;
}

/** @brief Проверить бинарный снимок новой фазы и чтение старого журнала. */
static void snapshots(void)
{
    tracker_snapshot();
    TrackerState a,b;
    std::vector<TrackerDrawPoint> points,received;
    tracker_get_snapshot(a,points);
    int fd[2]; check(socketpair(AF_UNIX,SOCK_STREAM,0,fd)==0,"socketpair");
    check(remote_send_result(fd[0],a,1,points)==0,"send snapshot");
    float ms=0;
    check(remote_recv_result(fd[1],b,ms,received)==0,"receive snapshot");
    check(b.algorithm==VO_PHASE && fabs(b.phase.dx-a.phase.dx)<1e-5 && b.X==a.X,"network phase and path");
    check(b.ref_age==a.ref_age,"network preserves recovery span");
    close(fd[0]);close(fd[1]);
    char path[]="/tmp/vo-snap-XXXXXX";
    int tmp=mkstemp(path); check(tmp>=0,"temporary snapshot"); close(tmp);
    check(snaplog_open(path,960,540)==0,"open snapshot writer");
    SnapExtra extra={}; snaplog_write(1,1,1,extra); snaplog_close();
    int w,h; SnapFrame frame;
    FILE *f=snaplog_read_open(path,w,h);
    check(f && snaplog_read(f,frame)==1,"read v2 snapshot");
    check(frame.s.algorithm==VO_PHASE && fabs(frame.s.phase.dx-a.phase.dx)<1e-5,"file phase");
    check(frame.s.ref_age==a.ref_age,"file preserves recovery span"); fclose(f);
    f=fopen(path,"wb"); SnapFileHdr hd={SNAP_MAGIC,1,960,540,0};
    SnapRec r={}; r.magic=SNAP_REC_MAGIC; r.X=12;
    fwrite(&hd,sizeof(hd),1,f);fwrite(&r,sizeof(r),1,f);fclose(f);
    f=snaplog_read_open(path,w,h);
    check(f && snaplog_read(f,frame)==1 && frame.s.algorithm==VO_KLT && frame.s.X==12,"old v1 snapshot");
    fclose(f);unlink(path);
}

/** @brief Проверяет короткую дугу, неизменный курс, пропуск IMU и смену шкалы времени. */
static void test_tilt_filter()
{
    TiltFilter filter;
    const double rad = CV_PI / 180;
    filter.update({1,179*rad,0,0}, 1, 20);
    const ImuSample next = filter.update({1,-179*rad,rad,1}, 1.02, 20);
    const double weight = std::exp(-1.0);
    check(fabs(next.roll/rad - (-179-2*weight))<1e-8, "roll wraps across 180 degrees");
    check(fabs(next.pitch/rad - (1-weight))<1e-8 && next.yaw==1, "tilt smoothing preserves yaw");
    filter.update({}, 1.04, 20);
    check(filter.update({1,0,rad,0}, 1.06, 20).roll==0, "missing attitude resets history");
    check(filter.update({1,rad,0,0}, 2, 20).pitch==0, "long gap resets tilt");
    check(filter.update({1,0,rad,0}, 1, 20).roll==0, "backwards clock resets tilt");
    check(filter.update({1,rad,rad,0}, 1.02, 0).roll==rad, "disabled tilt returns raw input");
}

/** @brief Выполнить детерминированные проверки. @return 0 при успехе. */
int main(void)
{
    test_tilt_filter();
    cv::setNumThreads(1);
    cv::Mat base(540,960,CV_8U); cv::RNG rng(123); rng.fill(base,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(base,base,cv::Size(9,9),2);
    TrackerParams *p=tracker_params(); p->phase_width=128;
    tracker_set_focal(2000); tracker_reset();
    tracker_update(base,-1,0);
    check(tracker_state()->initialized && tracker_state()->X==0,"first frame no displacement");
    for(int i=1;i<=10;i++) tracker_update(shifted(base,15*i),-1,i/30.);
    const TrackerState *s=tracker_state();
    printf("known translation: X %.3f (truth -150) Y %.3f\n",s->X,s->Y);
    check(s->ok && fabs(s->X+150)<6 && fabs(s->Y)<3,"phase translation sign and scale");
    check(s->points==0 && s->ms_klt==0 && s->ms_fill==0,"phase does not execute KLT");
    snapshots();
    double x=s->X;
    ImuSample imu={1,0,0,1.7};
    tracker_update(shifted(base,165),-1,11/30.,&imu);
    check(s->initialized && s->X==x,"IMU appearance cannot create a jump");
    tracker_update(shifted(base,180),-1,12/30.,&imu);
    check(s->ok && fabs(s->X-x+15)<2,"IMU heading origin kept continuous");
    x=s->X; tracker_update(base,-1,2,&imu);
    check(s->initialized && s->X==x,"time gap does not bridge missing frames");
    imu.yaw += 7.76*M_PI/180;
    tracker_update(base,-1,2.24036,&imu);
    check(s->initialized && s->X==x && fabs(s->psi-7.76*M_PI/180)<1e-6,
          "camera gap preserves IMU turn without a translation");
    const double heading=s->psi;
    ++imu.epoch;
    imu.yaw=-2.3;
    tracker_update(base,-1,2.49,&imu);
    check(s->initialized && s->X==x && fabs(s->psi-heading)<1e-6,
          "controller restart reanchors heading across camera gap");
    ++imu.epoch;
    imu.yaw=179*M_PI/180;
    tracker_update(base,-1,2.53,&imu);
    check(s->initialized && fabs(s->psi-heading)<1e-6,
          "new controller epoch reanchors even at normal frame rate");
    // На вход ФК поступает непрерывный yaw: -179 градусов после +179 соответствуют +181.
    imu.yaw=181*M_PI/180;
    tracker_update(base,-1,2.79,&imu);
    check(fabs(s->psi-heading-2*M_PI/180)<1e-6,"short turn across the yaw wrap after a gap");
    tracker_update(base,-1,2.83,nullptr);
    const double without_imu=s->psi;
    imu.yaw=0;
    tracker_update(base,-1,3.15,&imu);
    check(s->initialized && fabs(s->psi-without_imu)<1e-6,"gap after lost IMU reanchors heading");
    tracker_reset();
    imu={1,0,0,0}; tracker_update(base,-1,0,&imu);
    cv::Mat rotated;
    cv::warpAffine(base,rotated,cv::getRotationMatrix2D(cv::Point2f(480,270),3,1),base.size());
    imu.yaw=3*M_PI/180;
    tracker_update(rotated,-1,.04,&imu);
    check(s->ok && hypot(s->X,s->Y)<3 && fabs(s->psi-imu.yaw)<1e-6,"pure yaw is compensated, not integrated as translation");
    // Несколько наклонов подряд проверяют сохранение исходной ориентации опорного.
    // Одной пары недостаточно: перезапись маленького кадра проявляется на следующем шаге.
    tracker_reset();
    cv::Matx33d K(2000,0,480,0,2000,270,0,0,1);
    double worst=0;
    for(int i=0;i<=60;i++) {
        double roll=2*sin(i*.1)*M_PI/180;
        cv::Matx33d R(1,0,0,0,cos(roll),-sin(roll),0,sin(roll),cos(roll));
        cv::Mat image;
        cv::warpPerspective(base,image,cv::Mat(K*R.t()*K.inv()),base.size());
        imu={1,roll,0,0};tracker_update(image,-1,i/30.,&imu);
        if(i)check(s->ok,"pure roll sequence accepted");
        worst=std::max(worst,hypot(s->X,s->Y));
    }
    printf("pure roll sequence max false position: %.3f px\n",worst);
    check(worst<5,"repeated tilt does not corrupt reference orientation");
    // Независимая проекция физического монтажа: положительный крен вокруг −y,
    // положительный тангаж вокруг +x. Совмещённый наклон проверяет порядок вращений.
    p->imu_axes=ImuAxes::BodyFRD;
    p->tilt_filter_ms=0;
    tracker_reset();
    for (int i=0;i<=40;++i) {
        const double r=.04*sin(i*.2), a=.03*sin(i*.31);
        const cv::Matx33d pitch(1,0,0, 0,cos(a),-sin(a), 0,sin(a),cos(a));
        const cv::Matx33d roll(cos(r),0,-sin(r), 0,1,0, sin(r),0,cos(r));
        const cv::Matx33d orientation=pitch*roll;
        check(cv::norm(camera_tilt(r,a,ImuAxes::BodyFRD)-orientation)<1e-10,
              "nose-up image: physical roll and pitch axes");
        cv::Mat image;
        cv::warpPerspective(base,image,cv::Mat(K*orientation.t()*K.inv()),base.size());
        imu={1,r,a,0}; tracker_update(image,-1,i/30.,&imu);
        if(i) check(s->ok && hypot(s->X,s->Y)<5,"mounted phase: tilt without translation");
    }
    p->imu_axes=ImuAxes::Camera;
    p->tilt_filter_ms=20;
    for (const char *legacy_mode : {"klt", "height"}) {
        check(tracker_option("--vo-mode",legacy_mode)==1,"old board configs are readable");
        tracker_reset();
        tracker_update(base,-1,0,NULL,1);
        tracker_update(shifted(base,15),-1,.04,NULL,100);
        check(s->algorithm==VO_PHASE && s->ok && !s->initialized,"phase across former height threshold");
        tracker_update(shifted(base,30),-1,.08,NULL,NAN);
        check(s->ok && !s->no_height && fabs(s->X+30)<3,"missing range does not interrupt phase");
    }
    cv::Mat blank(base.size(),CV_8U,cv::Scalar(80));
    // После двух нечитаемых кадров измеряем полный мост, а не только последний шаг.
    tracker_reset();
    tracker_update(base,-1,0);
    tracker_update(shifted(base,15),-1,.03);
    x=s->X;
    tracker_update(blank,-1,.06); tracker_update(blank,-1,.09);
    check(!s->ok && s->X==x,"LOST holds position before recovery");
    tracker_update(shifted(base,60),-1,.12);
    check(s->ok && s->ref_age==3 && fabs(s->X+60)<4,"bridge recovers missing displacement");
    check(fabs(s->vx-500)<35,"recovered velocity uses full interval");
    snapshots();
    tracker_update(shifted(base,75),-1,.15);
    check(s->ok && s->ref_age==1 && fabs(s->X+75)<5,"next pair does not double count bridge");
    // Нельзя измерять мост через слишком длинную потерю или смену доступности IMU.
    tracker_reset();tracker_update(base,-1,0);tracker_update(blank,-1,.04);
    tracker_update(shifted(base,60),-1,.24);
    check(!s->ok && s->X==0,"expired anchor cannot recover");
    tracker_update(shifted(base,75),-1,.27);
    check(s->ok && fabs(s->X+15)<2,"normal tracking resumes after expired gap");
    tracker_reset();tracker_update(base,-1,0);tracker_update(blank,-1,.03);
    imu={1,0,0,0};tracker_update(shifted(base,30),-1,.06,&imu);
    check(s->initialized && s->X==0,"IMU change cancels recovery anchor");
    tracker_reset();tracker_update(base,-1,0,&imu);tracker_update(blank,-1,.03,&imu);
    cv::warpAffine(base,rotated,cv::getRotationMatrix2D(cv::Point2f(480,270),3,1),base.size());
    imu.yaw=3*M_PI/180;tracker_update(rotated,-1,.06,&imu);
    check(s->ok && s->ref_age==2 && hypot(s->X,s->Y)<3,"recovery compensates full IMU rotation");
    p->phase_response=0; tracker_reset();
    tracker_update(blank,-1,0); tracker_update(blank,-1,.04);
    check(!s->ok && s->X==0 && s->Y==0,"no texture must not integrate");
    // Подсказка неточна специально: измерение обязано вернуть полный сдвиг,
    // а не сам прогноз, и не менять следующую исходную опору.
    MaskedPhaseState hinted; MaskedPhaseResult hr;
    masked_phase_init(hinted,128,.2,.5,.2,0);
    masked_phase_update(hinted,base,2000,0,0,0,0,hr);
    masked_phase_update(hinted,shifted(base,60),2000,0,0,0,0,hr,0,cv::Point2d(40,0));
    check(hr.accepted && fabs(hr.delta.x-60)<3,"prediction plus measured residual equals full displacement");
    masked_phase_update(hinted,shifted(base,75),2000,0,0,0,0,hr);
    check(hr.accepted && fabs(hr.delta.x-15)<2,"prediction warp does not overwrite source reference");
    masked_phase_update(hinted,blank,2000,0,0,0,0,hr,0,cv::Point2d(10,0));
    check(!hr.accepted,"prediction alone cannot accept textureless measurement");
    // Большой кадр пуст: сдвиг можно получить только из переданной малой копии.
    masked_phase_init(hinted,128,.2,.5,.2,0);
    cv::Size phase_size(128,cvRound(base.rows*128.0/base.cols));
    cv::Mat first, next;
    cv::resize(base,first,phase_size,0,0,cv::INTER_AREA);
    cv::resize(shifted(base,15),next,phase_size,0,0,cv::INTER_AREA);
    cv::Mat saved=first.clone();
    cv::Rect spot(100,80,30,30);
    masked_phase_update(hinted,blank,2000,0,0,0,0,hr,0,{},spot,first);
    masked_phase_update(hinted,blank,2000,0,0,0,0,hr,0,{},spot,next);
    check(hr.accepted && fabs(hr.delta.x-15)<2,"hardware copy uses full-resolution pixel units");
    check(cv::norm(saved,first,cv::NORM_INF)==0,"spot mask preserves reusable small copy");
    // Два пикселя копии 64×36 соответствуют 60 пикселям исходного кадра по каждой оси.
    cv::Mat full(1080,1920,CV_8U,cv::Scalar(0)), tiny(36,64,CV_8U), moved;
    rng.fill(tiny,cv::RNG::UNIFORM,0,255);
    cv::warpAffine(tiny,moved,cv::Mat(cv::Matx23d(1,0,2,0,1,2)),tiny.size(),cv::INTER_NEAREST,cv::BORDER_WRAP);
    masked_phase_init(hinted,64,.2,.5,.2,0);
    masked_phase_update(hinted,full,2000,0,0,0,0,hr);
    check(hinted.previous.size()==tiny.size(),"CPU fallback uses 64x36");
    masked_phase_update(hinted,full,2000,1,0,0,0,hr,0,{}, {},tiny);
    masked_phase_update(hinted,full,2000,1,0,0,0,hr,0,{}, {},moved);
    check(hr.accepted && fabs(hr.delta.x-60)<2 && fabs(hr.delta.y-60)<2,
          "64x36 phase returns the expected displacement on both axes");
    check(tracker_option("--phase-width","nan")==-1 && tracker_option("--vo-mode","bad")==-1,"reject invalid configuration");
    tracker_reset();
    check(tracker_option("--phase-response-auto","-1")==-1, "reject negative adaptive threshold");

    p->phase_psr=0;
    p->phase_response=.01f;
    check(tracker_option("-phase-response-auto","0")==1, "disable adaptive threshold");
    tracker_reset(); tracker_update(base,-1,0); tracker_update(shifted(base,15),-1,.03);
    check(s->ok && s->phase_min_response==p->phase_response, "fixed response floor");
    check(tracker_option("--phase-response-auto","10000")==1, "enable adaptive threshold");
    tracker_reset(); tracker_update(base,-1,0); tracker_update(shifted(base,15),-1,.03);
    check(!s->ok && s->phase_min_response>s->phase.response, "background raises effective threshold");
    puts("VO core checks passed"); return 0;
}
