/** @file metric_track_test.cpp
 * @brief Проверка выбора масштаба, запоздалых ответов и завершения очереди.
 */
#include "../src/vo/metric_track.h"
#include <vector>
#include <cstring>
#include <cstdlib>

static std::vector<MetricResult> rows; ///< Записи приложения в порядке завершения.
/** @brief Принимает один завершённый шаг. @param[in] r Результат шага. */
static void save(const MetricResult &r) { rows.push_back(r); }
/** @brief Проверка действует и в Release. @param[in] condition Ожидаемое условие. */
static void check(bool condition) { if (!condition) std::abort(); }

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
    check(corrected.h==1 && corrected.dist==2 && !strcmp(corrected.src,"jc02"));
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
    check(std::abs(tilted.h-1.62759536)<.0005 && tilted.laser_m==2);
    h.samples[h.count++]={20.12,2000,2,4};
    auto unavailable = frame(7,20.12,20.12,NAN);
    check(unavailable.h==4 && std::isnan(unavailable.laser_vertical_m));
}

/** @brief Прогоняет управляемый поток экспозиций и ответов датчиков. @return 0 при успехе. */
int main()
{
    test_zncc_prediction();
    test_laser_tilt();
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
    check(rows.size()==3 && rows.back().dist==4 && rows.back().laser_seq==2);
    frame(3,12);
    h.samples[h.count++] = {1.4,-1,10,3};
    frame(4,14);
    check(rows.size()==5 && rows[3].fc_m==11 && rows[4].dist==28);
    check(!strcmp(rows[3].src,"fc_relative"));
    frame(5,NAN);
    check(std::isnan(rows.back().h) && rows.back().dist==28);
    h.samples[h.count++] = {1.6,3000,10,4};
    frame(6,NAN);
    frame(7,NAN);
    h.samples[h.count++] = {1.8,3000,10,5};
    frame(8,NAN);
    check(rows.size()==9 && rows.back().dist==34 && !strcmp(rows.back().src,"jc02"));
    frame(9,20);
    h.count=0;  // перезапуск: старые и новые опоры никогда не образуют пару
    frame(10,20);
    check(rows[9].dist==34 && rows[10].dist==54);
    frame(11,20,false);
    frame(12,20);
    frame(13,20,true,2);
    check(rows.back().dist==54);
    h.samples[h.count++] = {2.3,3000,20,1};
    frame(14,20,true,2);
    track.finish(save);
    check(rows.size()==15 && rows.back().dist==74 && !strcmp(rows.back().reason,"end_of_stream"));
    track.finish(save);
    check(rows.size()==15);
    return 0;
}
