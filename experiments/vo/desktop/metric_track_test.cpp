/** @file metric_track_test.cpp
 * @brief Проверка выбора масштаба, запоздалых ответов и завершения очереди.
 */
#include "../src/vo/metric_track.h"
#include "../src/vo/phase_heading.h"
#include "../src/vo/phase_position.h"
#include <vector>
#include <cstring>
#include <cstdlib>
#include <cstdio>

static std::vector<MetricResult> rows; ///< Записи приложения в порядке завершения.
/** @brief Принимает один завершённый шаг. @param[in] r Результат шага. */
static void save(const MetricResult &r) { rows.push_back(r); }
/** @brief Проверка действует и в Release. @param[in] condition Ожидаемое условие. */
#define check(condition) do { if (!(condition)) { std::fprintf(stderr, "Failed at line %d: %s\n", __LINE__, #condition); std::abort(); } } while (0)

/** @brief Проверяет общий профиль орто-ФК, задержку на прямой и границы истории. */
static void test_phase_study()
{
    PhaseHeading base{}, study{};
    for (int i=0;i<5;++i) {
        double t=1.+i*.04;
        const PhaseGyro v{t,0.,.1};
        phase_heading_update(base,t,1,0,-.35,0,&v,1,0,0,10.);
        phase_heading_update(study,t,1,0,-.35,0,&v,1,0,0,10.,true);
    }
    check(base.gain==1. && std::abs(study.gain-(1.-.006/.9))<1e-10);
    check(phase_noise_weight(.01,10.)==0. && phase_noise_weight(.01,30.)==1.);
    PhasePosition s{};
    double x=0, y=0;
    // Неравномерные отсчёты и несколько оборотов кольца. Окно режет первый отрезок.
    for (int i=0;i<81;++i) {
        const double t=i*.04+(i%2)*.01;
        x=10*t; y=-2*t;
        phase_position_update(s,1,{t,x,y,0},x,y);
        if (i>12) {
            check(std::abs(s.age-.24)<1e-10);
            check(std::abs(x-10*(t-.24))<1e-10 && std::abs(y+2*(t-.24))<1e-10);
        }
    }
    phase_position_update(s,2,{3.24,0,0,1},x,y);
    check(s.count==1 && s.age==0);
    x=45; y=8;
    phase_position_update(s,2,{3.28,4,2,1},x,y);
    check(x==45 && y==8 && s.age==0);
    phase_position_update(s,2,{4,1,1,0},x,y);
    check(s.count==1 && x==45 && y==8);
    phase_position_update(s,2,{4.04,NAN,1,0},x,y);
    check(s.count==0 && x==45 && y==8);
}

/** @brief Проверяет привязку окна к отложенному кадру, выдачу и отсутствие обратной связи. */
static void test_phase_output()
{
    MetricTrack track(100,false,true);
    M01History h{};
    h.samples[h.count++] = {1,2000,10,1};
    for (int i=0;i<3;++i) {
        MetricFrame f{i,TM_OK,1+i*.04,10.*i,-20.*i,10.,1,true,false};
        f.phase_noise = i==2 ? 1. : 0.;
        track.update(f,h,save);
    }
    // Оба шага ждут лазер. На остановке они завершаются по высоте контроллера.
    check(rows.size()==1);
    track.finish(save);
    check(rows.size()==3 && std::abs(rows[1].x-.5)<1e-9 && std::abs(rows[1].y-1.)<1e-9);
    const auto &r=track.result();
    check(std::abs(r.x-4./3.)<1e-9 && std::abs(r.y-8./3.)<1e-9);
    check(r.integral_x==2. && r.current_y==4. && std::abs(r.dist-std::sqrt(20.))<1e-9);
    check(rows.back().x==r.x && std::abs(r.mean_age_s-.08/3.)<1e-9);
    rows.clear();
}

/** @brief Проверяет проекцию гироскопа, переход ±π, перекрытие окон и паузы. */
static void test_phase_heading()
{
    const double pi = std::acos(-1.);
    PhaseHeading heading{};
    for (int i=0; i<5; ++i) {
        const double t = 1 + .04*i;
        const double yaw = std::remainder(pi-.01+.02*i,2*pi);
        // При таком наклоне GyrY даёт 1 рад/с, тогда как ATT меняется на 0,5 рад/с.
        PhaseGyro samples[] = {{t-.05,1,0},{t-.01,1,0},{t+.01,0,500}};
        const double a = phase_heading_update(heading,t,1,pi/6,pi/3,yaw,samples,3);
        check(std::abs(a - (i>0 ? -.016*(i-1) : 0)) < 1e-9);
    }
    // Смещение 0,003 рад/с при задержке 95 мс. Реальный поворот отличается от ATT.
    PhaseHeading delayed{}, calibrated{};
    for (int i=0; i<100; ++i) {
        const double t = 1 + i*.04;
        PhaseGyro v{t-.095,.002,.003};
        phase_heading_update(delayed,t,1,0,0,.01*t,&v,1,0,.003);
        phase_heading_update(calibrated,t,1,pi/6,0,0,&v,1,.002,.003);
    }
    check(std::abs(delayed.rotation - .8*.01*.04*96) < 1e-9);
    check(calibrated.rotation == 0 && calibrated.matched > 4.8);
    const double frozen = delayed.rotation;
    check(phase_heading_update(delayed,5,1,0,0,1,nullptr,0)==frozen);
    const double last = heading.rotation;
    check(phase_heading_update(heading,1.5,1,0,0,1,nullptr,0)==last);
    PhaseGyro fresh[] = {{1.52,0,0},{1.56,0,0}};
    check(std::abs(phase_heading_update(heading,1.56,1,0,0,2,fresh,2)-last)<1e-9);
    check(phase_heading_update(heading,1.6,2,0,0,2,nullptr,0)==0);
}

/** @brief Проверяет знак поворота, сохранение длины шага и резервную высоту ФК. */
static void test_phase_metric()
{
    MetricTrack turn(2, false, true);
    M01History h{};
    turn.update({0,TM_OK,1,0,0,2,1,true,false},h,nullptr);
    turn.update({1,TM_OK,1.04,1,0,2,1,true,false,1.04,1,{},std::acos(0.)},h,nullptr);
    check(std::abs(turn.result().x)<1e-9 && std::abs(turn.result().y-1)<1e-9);
    check(std::abs(turn.result().dist-1)<1e-9);

    MetricTrack height(100, false, true);
    auto step = [&](int id, int mm, double fc, unsigned epoch) {
        const double t = 1+.04*id;
        h.samples[h.count++] = {t,mm,1,(uint64_t)id+1};
        height.update({id,TM_OK,t,100.*id,0,fc,epoch,true,false,t,1},h,nullptr);
        return height.result();
    };
    step(0,1000,2,1);
    check(step(1,1000,2,1).h==0);
    auto fallback = step(2,-1,4,1);
    check(fallback.h==1 && !strcmp(fallback.src,"fc_corrected"));
    step(3,-1,4,2);
    auto reset = step(4,-1,4,2);
    check(reset.h==4 && !strcmp(reset.src,"fc_relative"));
}

/** @brief Проверяет вектор через смену опоры, время прогноза и запрет повторного счёта. */
static void test_phase_gap()
{
    MetricTrack track(2, false, true);
    M01History laser{};
    int frame = 0;
    auto step = [&](double t, double x, bool lost=false, bool init=false, unsigned epoch=1) {
        track.update({frame++,lost ? TM_LOST : TM_OK,t,x,-x,2,epoch,!lost,init},laser,nullptr);
        return track.result();
    };
    check(step(1,0,true,true).mode == TM_LOST);
    check(step(1.04,1).measured);
    step(1.12,3);
    const auto gap = step(1.36,3,true,true);
    check(!gap.measured && gap.mode == TM_PRED && std::abs(gap.x-9)<1e-9 &&
          std::abs(gap.y-9)<1e-9 && std::abs(gap.dist-9*std::sqrt(2.))<1e-9);
    check(std::abs(step(1.40,4).x-10)<1e-9);
    check(step(1.44,4,true).mode == TM_PRED);
    // Мост со старой опоры не должен повторно добавлять уже учтённый шаг.
    check(std::abs(step(1.48,6).x-12)<1e-9);
    step(1.52,7);
    step(1.56,8);
    check(step(1.80,8,true,true,2).mode == TM_LOST);
    step(1.84,9,false,false,2);
    step(1.88,10,false,false,2);
    check(step(2.12,10,true,true,2).mode == TM_PRED);
    check(step(2.33,10,true,true,2).mode == TM_LOST);
}

/** @brief Одна пауза камеры допускает прогноз по двум свежим шагам без повторного счёта. */
static void test_phase_pause()
{
    MetricTrack track(2, false, true);
    M01History laser{};
    int frame = 0;
    auto step = [&](double t, double x, bool lost=false, unsigned epoch=1) {
        track.update({frame++,lost ? TM_LOST : TM_OK,t,x,0,2,epoch,!lost,lost},laser,nullptr);
        return track.result();
    };
    step(1,0,true);
    step(1.04,1);
    step(1.08,3);
    step(1.16,7);
    // Два последних шага дают 6 м за 120 мс. Первый медленный шаг не входит.
    const auto p = step(1.76,7,true);
    check(!p.measured && p.mode == TM_PRED && std::abs(p.x-37)<1e-9 &&
          std::abs(p.dist-37)<1e-9);
    check(std::abs(step(1.80,9).x-39)<1e-9);
    check(step(2.30,9,true).mode == TM_LOST);
    step(2.34,10);
    step(2.38,11);
    check(step(3.40,11,true).mode == TM_LOST);
    step(3.44,12);
    step(3.48,13);
    check(step(4.00,13,true,2).mode == TM_LOST);
}

/** @brief Проверить усреднение по времени, восстановление по старой опоре и сброс истории. */
static void test_zncc_prediction()
{
    MetricTrack track(2, true);  // При H=2 м один пиксель соответствует одному метру.
    M01History laser{};
    int frame = 0;
    auto step = [&](double t, TrackMode mode, double x, double y, bool init=false) {
        track.update({frame++,mode,t,x,y,2,0,mode==TM_OK,init},laser,nullptr);
        return track.result();
    };
    step(1,TM_LOST,0,0,true);
    check(step(1.04,TM_LOST,0,0).mode == TM_LOST);
    step(1.08,TM_OK,0,0);
    step(1.12,TM_OK,3,0);
    step(1.20,TM_OK,3,-4);
    // За 0,12 с пройдено 7 м, приращение координат (+3,+4).
    auto predicted = step(1.26,TM_LOST,3,-4);
    check(predicted.mode == TM_PRED && !strcmp(predicted.reason,"mean_ok_speed"));
    check(std::abs(predicted.dist-10.5)<1e-9 && std::abs(predicted.x-4.5)<1e-9 &&
          std::abs(predicted.y-6)<1e-9);
    check(std::abs(step(1.32,TM_LOST,3,-4).dist-14)<1e-9);
    check(std::abs(step(1.38,TM_OK,100,-100).dist-17.5)<1e-9);
    check(std::abs(step(1.42,TM_OK,101,-100).dist-18.5)<1e-9);
    check(step(2,TM_LOST,101,-100,true).mode == TM_LOST);
    check(step(2.04,TM_LOST,101,-100).mode == TM_LOST);
}

/** @brief Проверяет проекцию до фильтрации, время углов и резерв при их потере. */
static void test_laser_tilt()
{
    const double rad = std::acos(-1.) / 180.;
    const double down = metric_beam_down(-30*rad,20*rad);
    check(std::abs(2*down-1.62759536)<1e-8);
    check(metric_beam_down(0,0)==1 && std::isnan(metric_beam_down(90*rad,0)));
    check(std::isnan(metric_beam_down(0,120*rad)) && std::isnan(metric_beam_down(NAN,0)));
    MetricTrack track(100);
    M01History h{};
    auto frame = [&](int id, double t, double pose_t, double factor) {
        track.update({id,TM_OK,t,100.*id,0,4,1,true,false,pose_t,factor},h,nullptr);
        return track.result();
    };
    h.samples[h.count++]={10,1000,1,1};
    frame(0,10,10,1);
    frame(1,10.04,10.04,.75);
    h.samples[h.count++]={10.08,2000,1,2};
    // Дальность изменилась вдвое исключительно из-за наклона. Вертикаль остаётся 1 м.
    auto corrected = frame(2,10.08,10.08,metric_beam_down(60*rad,0));
    check(corrected.laser_zero_m==1 && corrected.h==0 && corrected.dist==0 && !strcmp(corrected.src,"jc02"));
    check(std::isnan(corrected.laser_m) && corrected.laser_vertical_m==1);
    // Старые углы нельзя применять к свежему ответу дальномера.
    h.samples[h.count++]={10.5,2000,1,3};
    auto stale = frame(3,10.5,10.08,.5);
    check(stale.h==4 && std::isnan(stale.laser_vertical_m) && !strcmp(stale.src,"fc_relative"));
    track.finish(nullptr);
    h={};
    h.samples[h.count++]={20,2000,2,1};
    frame(4,20,20,down);
    frame(5,20.04,20.04,down);
    h.samples[h.count++]={20.06,2000,2,2};
    h.samples[h.count++]={20.08,2000,2,3};
    auto tilted = frame(6,20.08,20.08,down);
    check(tilted.h==0 && std::abs(tilted.laser_zero_m-1.62759536)<.0005 && tilted.laser_m==2);
    h.samples[h.count++]={20.12,2000,2,4};
    auto unavailable = frame(7,20.12,20.12,NAN);
    check(unavailable.h==4 && std::isnan(unavailable.laser_vertical_m));
}

/** @brief Проверяет ошибку на старте и позднее появление дальности уже в воздухе. */
static void test_late_laser()
{
    MetricTrack track(100);
    M01History history{};
    auto step = [&](int id, double t, int mm, double fc) {
        history.samples[history.count++] = {t,mm,1,(uint64_t)id+1};
        track.update({id,TM_OK,t,100.*id,0,fc,1,true,false,t,1},history,nullptr);
        return track.result();
    };
    auto start = step(0,1,-1,.3);
    check(start.h==.3 && !strcmp(start.src,"fc_relative") && std::isnan(start.laser_zero_m));
    step(1,3,-1,4);
    step(2,3.1,6700,4);
    auto joined = step(3,3.2,6700,4);
    check(std::abs(joined.h-4)<1e-9 && std::abs(joined.laser_zero_m-2.7)<1e-9);
    auto error = step(4,3.3,-1,4.2);
    check(std::abs(error.h-4.1)<1e-9 && !strcmp(error.src,"fc_relative"));
    step(5,3.4,7000,NAN);
    auto recovered = step(6,3.5,7000,NAN);
    check(std::abs(recovered.h-4.3)<1e-9 && !strcmp(recovered.src,"jc02"));
}

/** @brief Проверяет границы поправки гироскопа и сброс при смене эпохи. */
static void test_phase_rate_noise()
{
    PhaseHeading h{};
    for (int i=0; i<300; ++i) {
        const double t = 1.+.04*i;
        const PhaseGyro sample{t,0.,i%2 ? 0.4 : 0.};
        phase_heading_update(h,t,1,0,0,.2*t,&sample,1,0,0,i<100 ? NAN : 100.);
        check(h.gain >= 1.-.03/.8 && h.gain <= 1.);
        if (i<100) check(h.gain==1.);
    }
    check(std::abs(.8*(1.-h.gain)-.03)<1e-9);
    phase_heading_update(h,14,2,0,0,0,nullptr,0,0,0,100.);
    check(h.gain==1. && h.rate_energy==0. && h.rotation==0.);
}

/** @brief Проверяет движение проекции при подъёме и оценку на прямой с пропусками. */
static void test_phase_projection()
{
    M01History laser{};
    MetricTrack lift(10,false,true);
    auto pose = [&](int i, double height, unsigned epoch) {
        lift.update({i,TM_OK,1.+.04*i,0,0,height,epoch,true,false,NAN,NAN,{},0,
                     0.,std::atan(.5),0.},laser,nullptr);
        return lift.result();
    };
    pose(0,10,1);
    check(std::abs(pose(1,10.5,1).y+.2)<1e-9);
    check(std::abs(pose(2,12,1).y+.2)<1e-9);
    check(std::abs(pose(3,12.5,2).y+.2)<1e-9);
    pose(4,1,3);
    check(std::abs(pose(5,1.5,3).y+.2)<1e-9);
    check(std::abs(pose(6,2,3).y+.3)<1e-9);
    MetricTrack line(10,false,true);
    for (int i=0; i<200; ++i) {
        const double t = 1.+.04*i+(i>=55 ? .08 : 0.);
        const double x = 5.*(t-1.);
        line.update({i,TM_OK,t,x+(i==100 ? .1 : 0.),0,10,1,true,false,NAN,NAN,{},0,
                     0.,0.,0.},laser,nullptr);
        // Одиночный выброс не должен смещать последующие исходные координаты.
        check(std::abs(line.result().x-x) < (i>=100 && i<172 ? .01 : 1e-8));
    }
}

/** @brief Проверить независимость нуля от частоты кадров, выбросов и высоты контроллера. */
static void test_verified_ground()
{
    for (int variant=0; variant<=10; ++variant) {
        MetricTrack track(100,false,true,MetricTrack::PHASE,MetricTrack::VERIFIED);
        M01History h{};
        rows.clear();
        for (int i=0;i<=50;++i) {
            const double t=10.+i*.04;
            const unsigned epoch=variant==9 && i>=40 ? 2 : 1;
            const double down=variant==4 ? .75 : 1.;
            if (i%5==0 && !(variant==5 && i>5)) {
                const int j=i/5;
                int mm=j==1 || j==3 ? 400 : 300;
                if (variant==1) mm=100;                  // Слишком близко.
                if (variant==2) mm=3300;                 // На руках при запуске.
                if (variant==3) mm=j%2 ? 500 : 200;      // Большой разброс.
                if (variant==6) mm=j%3 ? 300 : -1;       // Разрывы серии.
                if (variant==7) mm=94500;                // Ложная дальняя цель.
                if (variant==10) mm=300;
                const uint64_t session=variant==8 && i>=40 ? 2 : 1;
                const uint64_t seq=variant==10 ? 1 : j+1;
                h.samples[h.count++]={t,mm,session,seq};
            }
            track.update({i,TM_OK,t,double(i),0,3.3,epoch,true,false,t,down},h,save);
        }
        check(!rows.empty());
        for (const auto &r:rows) {
            if (r.frame<=20 || (variant!=0 && variant!=8 && variant!=9))
                check(!r.laser_zero_valid && !std::isfinite(r.laser_zero_m));
        }
        if (variant==0 || variant==8 || variant==9) {
            check(rows[30].laser_zero_valid && std::abs(rows[30].laser_zero_m-.3)<1e-8);
            check(rows.back().laser_zero_valid==(variant==0));
        }
        if (variant==2) {
            check(!strcmp(rows.back().reason,"laser_no_zero"));
            check(std::abs(rows.back().h-3.3)<1e-8);
        }
    }
    // После длительной слепой зоны нельзя назначить ноль даже по стабильной серии.
    MetricTrack late(100,false,true,MetricTrack::PHASE,MetricTrack::VERIFIED);
    M01History h{};
    for (int i=0;i<=40;++i) {
        const double t=10.+i*.2;
        if (i>=27) h.samples[h.count++]={t,300,1,(uint64_t)i};
        late.update({i,TM_OK,t,0,0,.1,1,true,false,t,1.},h,nullptr);
    }
    check(!late.result().laser_zero_valid && std::isnan(late.result().laser_zero_m));
    rows.clear();
}

/** @brief Проверить поздний захват дальности, обрыв, смену сеанса и скачок на старте GRF-500. */
static void test_grf_absolute()
{
    MetricTrack track(100,false,true,MetricTrack::PHASE,MetricTrack::GRF_ABSOLUTE);
    M01History h{};
    rows.clear();
    // Нет площадки в первые 11 секунд. Две случайные дальности не разрешают шаг.
    const int values[]={-1,2300,600,1700,1700,1700,1700,-1,1800,1800,1800,1800,1800,1800};
    for (int i=0;i<14;++i) {
        const double t=i==0 ? 1. : 12.+i*.2;
        const uint64_t session=i>=11 ? 32 : 31;
        h.samples[h.count++]={t,values[i],session,(uint64_t)i+1};
        track.update({i,TM_OK,t,double(i),0,3.5,4,true,false,t,1.},h,save);
        const auto &r=track.result();
        check(!r.laser_zero_valid && std::isnan(r.laser_zero_m));
        const bool ready=i==5 || i==6 || i==10 || i==13;
        check(r.grf_confirmed==ready && r.measured==ready);
        if (ready) check(std::abs(r.h-values[i]*.001)<1e-8);
        if (i<5) check(r.dist==0);
    }
    check(std::abs(track.result().dist-.070)<1e-8);
    rows.clear();
}

/** @brief Прогоняет управляемый поток экспозиций и ответов датчиков. @return 0 при успехе. */
int main()
{
    test_grf_absolute();
    test_verified_ground();
    test_phase_rate_noise();
    test_phase_projection();
    test_phase_heading();
    test_phase_study();
    test_phase_output();
    test_phase_metric();
    test_phase_gap();
    test_phase_pause();
    test_zncc_prediction();
    test_laser_tilt();
    test_late_laser();
    check(std::isnan(metric_fc_height(5,4,false,10,.3)));
    check(std::isnan(metric_fc_height(5,5.1,false,10,.3)));
    check(std::isnan(metric_fc_height(5,0,true,10,.3)));
    check(metric_fc_height(5,4.8,false,10,.3)==10.3);
    check(metric_fc_height(5,5.1,true,-1,.3)==.1);
    MetricTrack track(100);
    M01History h{};
    auto frame = [&](int n, double fc, bool tracked=true, unsigned epoch=1) {
        track.update({n,0,1+n*.1,100.*n,0,fc,epoch,tracked,false,1+n*.1,1},h,save);
    };
    h.samples[h.count++] = {1,2000,10,1};
    frame(0,10);
    frame(1,10);
    check(rows.size()==1);
    h.samples[h.count++] = {1.2,2000,10,2};
    frame(2,10);
    check(rows.size()==3 && std::abs(rows.back().dist)<1e-9 && rows.back().laser_seq==2);
    frame(3,12);
    h.samples[h.count++] = {1.4,-1,10,3};
    frame(4,14);
    check(rows.size()==5 && rows[3].fc_m==11 && rows[4].dist==24);
    check(!strcmp(rows[3].src,"fc_relative"));
    frame(5,NAN);
    check(std::isnan(rows.back().h) && rows.back().dist==24);
    h.samples[h.count++] = {1.6,3000,10,4};
    frame(6,NAN);
    frame(7,NAN);
    h.samples[h.count++] = {1.8,3000,10,5};
    frame(8,NAN);
    check(rows.size()==9 && rows.back().dist==26 && !strcmp(rows.back().src,"jc02"));
    frame(9,20);
    h.count=0;  // перезапуск: старые и новые опоры никогда не образуют пару
    frame(10,20);
    check(rows[9].dist==26 && rows[10].dist==46);
    frame(11,20,false);
    frame(12,20);
    frame(13,20,true,2);
    check(rows.back().dist==46);
    h.samples[h.count++] = {2.3,3000,20,1};
    frame(14,20,true,2);
    track.finish(save);
    check(rows.size()==15 && rows.back().dist==66 && !strcmp(rows.back().reason,"end_of_stream"));
    track.finish(save);
    check(rows.size()==15);
    return 0;
}
