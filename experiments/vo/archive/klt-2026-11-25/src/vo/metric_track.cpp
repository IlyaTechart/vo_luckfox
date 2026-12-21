/** @file metric_track.cpp
 * @brief Выбор масштаба JC02-1 / относительная высота ФК для интервала движения.
 */
#include "metric_track.h"
#include <algorithm>

double metric_fc_height(double capture, double received, bool aligned, double relative, double offset)
{
    if (!(received > 0) || !std::isfinite(relative + offset)) return NAN;
    // При TIMESYNC fc_frame уже ограничил возраст исходной опоры до 0,5 с.
    if (!aligned && !(capture >= received && capture - received <= 0.5)) return NAN;
    return std::max(0.1, relative + offset);
}

void MetricTrack::update(const MetricFrame &frame, const M01History &laser, Writer writer)
{
    if (have_previous && !(frame.t > previous.t)) {
        finish(writer);
        have_previous = false;
    }
    const char *skip = nullptr;
    if (!frame.tracked) skip = "tracking_lost";
    else if (!have_previous || !previous.tracked || frame.initialized) skip = "new_reference";
    else if (!(focal > 0) || !std::isfinite(focal)) skip = "invalid_focal";
    double fc = have_previous && previous.fc_epoch == frame.fc_epoch ? (previous.fc_m + frame.fc_m) * 0.5 : NAN;
    pending.push_back({frame,previous.t,frame.px-previous.px,previous.py-frame.py,fc,m01_recent_scale(&laser,frame.t),skip});
    previous = frame;
    have_previous = true;
    resolve(laser,frame.t,false,writer);
}

void MetricTrack::finish(Writer writer)
{
    resolve(M01History{},0,true,writer);
    have_previous = false;
}

/** @brief Завершает шаги ровно один раз. Для интерполяции необходим ответ до начала шага.
 * @param[in] laser Доступные измерения. @param[in] now Время последнего кадра.
 * @param[in] closing Завершить без ожидания. @param[in] writer Получатель результата.
 */
void MetricTrack::resolve(const M01History &laser, double now, bool closing, Writer writer)
{
    while (!pending.empty()) {
        const Step &s = pending.front();
        const M01Reading *left = nullptr, *right = nullptr;
        for (size_t i = 0; i < laser.count; ++i) {
            const auto &v = laser.samples[i];
            if (v.t <= s.begin) left = &v;
            if (v.t >= s.frame.t) { right = &v; break; }
        }
        const bool active = left && left->mm > 0 && s.frame.t - left->t <= M01_MAX_GAP_S;
        if (!s.skip && active && !right && !closing && now-left->t <= M01_MAX_GAP_S &&
            laser.samples[laser.count-1].mm > 0) break;

        total.t = s.frame.t;
        total.frame = s.frame.id;
        total.mode = s.frame.mode;
        total.fc_m = s.fc_m;
        total.frame_fc_m = s.frame.fc_m;
        total.recent_laser_m = s.recent_laser_m;
        total.laser_m = s.skip ? NAN : m01_interval_scale(&laser,s.begin,s.frame.t);
        total.h = NAN;
        total.src = "missing";
        total.reason = s.skip;
        const auto *sample = right ? right : left;
        total.laser_session = sample ? sample->session : 0;
        total.laser_seq = sample ? sample->seq : 0;
        if (!s.skip) {
            if (std::isfinite(total.laser_m)) {
                total.h = total.laser_m;
                total.src = "jc02";
                total.reason = "laser_confirmed";
            } else {
                total.reason = closing ? "end_of_stream" : right && left ? "laser_rejected" : "laser_unavailable";
                if (std::isfinite(s.fc_m)) {
                    total.h = s.fc_m;
                    total.src = "fc_relative";
                }
            }
            if (std::isfinite(total.h)) {
                const double k = total.h / focal;
                total.x += s.dx*k;
                total.y += s.dy*k;
                total.dist += std::hypot(s.dx,s.dy)*k;
            }
        }
        if (writer) writer(total);
        pending.pop_front();
    }
}
