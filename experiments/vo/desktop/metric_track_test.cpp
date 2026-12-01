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

/** @brief Прогоняет управляемый поток экспозиций и ответов датчиков. @return 0 при успехе. */
int main()
{
    check(std::isnan(metric_fc_height(5,4,false,10,.3)));
    check(std::isnan(metric_fc_height(5,5.1,false,10,.3)));
    check(std::isnan(metric_fc_height(5,0,true,10,.3)));
    check(metric_fc_height(5,4.8,false,10,.3)==10.3);
    check(metric_fc_height(5,5.1,true,-1,.3)==.1);
    MetricTrack track(100);
    M01History h{};
    auto frame = [&](int n, double fc, bool tracked=true, unsigned epoch=1) {
        track.update({n,0,1+n*.1,100.*n,0,fc,epoch,tracked,false},h,save);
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
