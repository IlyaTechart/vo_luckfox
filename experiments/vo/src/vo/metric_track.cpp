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

double metric_beam_down(double roll, double pitch)
{
    const double down = std::cos(roll) * std::cos(pitch);
    return down > 1e-6 ? down : NAN;
}

/** @brief Проецирует каждый ответ до проверки скачков и усреднения высоты.
 * @param[in] laser Сырые ответы по времени приёма. @param[in] frame Углы для обновления истории.
 * @return История вертикальных расстояний в мм, -1 при отсутствии опоры.
 */
M01History MetricTrack::project(const M01History &laser, const MetricFrame &frame)
{
    constexpr double max_age = 0.2; // Тот же предел удержания углов, что в fc_frame.
    if (have_previous && previous.fc_epoch != frame.fc_epoch) tilts.clear();
    if (std::isfinite(frame.tilt_t) && (tilts.empty() || frame.tilt_t > tilts.back().t))
        tilts.push_back({frame.tilt_t, frame.down});
    // Две дополнительные пары нужны сглаживателю дальности перед ожидающим шагом.
    while (!tilts.empty() && frame.t - tilts.front().t > 4*M01_MAX_GAP_S + max_age)
        tilts.pop_front();

    M01History vertical = laser;
    for (size_t i = 0; i < vertical.count; ++i) {
        auto &sample = vertical.samples[i];
        if (sample.mm <= 0) continue;
        auto after = std::upper_bound(tilts.begin(), tilts.end(), sample.t,
            [](double t, const Tilt &pose) { return t < pose.t; });
        const int slant_mm = sample.mm;
        sample.mm = -1;
        if (after == tilts.begin()) continue;
        const auto &before = *std::prev(after);
        const double age = sample.t - before.t;
        if (age > max_age) continue;
        double down = before.down;
        if (age > 0 && after != tilts.end() && after->t - before.t <= max_age)
            down += (after->down - before.down) * age / (after->t - before.t);
        if (down > 0 && down <= 1) sample.mm = (int)std::lround(slant_mm * down);
    }
    return vertical;
}

/** @brief Подтвердить площадку только на старте по независимым пакетам дальномера.
 * @param laser История дальностей вдоль луча. @param vertical Те же ответы с учётом наклона.
 * @param frame Экспозиция, на которой уже доступна вся серия.
 */
void MetricTrack::check_ground(const M01History &laser, const M01History &vertical, const MetricFrame &frame)
{
    constexpr size_t count = 5;
    if (ground.epoch != frame.fc_epoch || !vertical.count ||
        vertical.samples[vertical.count-1].session != ground.session) ground = {};
    // Измерение в воздухе или после позднего перезапуска не может заменить площадку.
    if (std::isfinite(ground.m) || frame.t-start_t > 5 || vertical.count < count) return;
    const size_t first = vertical.count-count;
    const auto *v = vertical.samples+first;
    const auto &last = v[count-1];
    if (!last.session || !(v[0].t >= start_t && last.t <= frame.t &&
        frame.t-last.t <= .2 && last.t-v[0].t >= .35)) return;
    int mm[count];
    for (size_t i=0; i<count; ++i) {
        const int raw = laser.samples[first+i].mm;
        // Не принимаем дальнюю стену за землю при большом наклоне.
        if (v[i].session != last.session || v[i].mm < zero_min_mm || v[i].mm > zero_max_mm ||
            raw < zero_min_mm || v[i].mm < .95*raw) return;
        if (i && (v[i].seq != v[i-1].seq+1 || !(v[i].t-v[i-1].t >= .06 &&
                                               v[i].t-v[i-1].t <= .6))) return;
        mm[i] = v[i].mm;
    }
    std::sort(mm,mm+count);
    if (mm[count-1]-mm[0] <= 100)
        ground = {frame.t, mm[count/2]*.001, last.session, frame.fc_epoch};
}

void MetricTrack::update(const MetricFrame &frame, const M01History &laser, Writer writer)
{
    if (have_previous && !(frame.t > previous.t)) {
        finish(writer);
        have_previous = false;
    }
    if (!have_previous) start_t = frame.t;
    const char *skip = nullptr;
    if (!frame.tracked) skip = "tracking_lost";
    // После INIT ФК уже измеряет пару от новой опоры. После обычного LOST
    // мост может захватывать ранее спрогнозированное движение.
    else if (!have_previous || frame.initialized ||
             (!previous.tracked && !(predict_phase && previous.initialized))) skip = "new_reference";
    else if (!(focal > 0) || !std::isfinite(focal)) skip = "invalid_focal";
    double fc = have_previous && previous.fc_epoch == frame.fc_epoch ? (previous.fc_m + frame.fc_m) * 0.5 : NAN;
    double dx = frame.px-previous.px, dy = previous.py-frame.py;
    if (predict_phase && std::isfinite(frame.rotation) && frame.rotation != 0) {
        // Поворачиваем только новый шаг. История скорости уже хранится в исправленных осях.
        const double c = std::cos(frame.rotation), s = std::sin(frame.rotation);
        const double x = dx*c - dy*s;
        dy = dx*s + dy*c;
        dx = x;
    }
    double offset_x = 0, offset_y = 0;
    const double dh = frame.fc_m-previous.fc_m;
    if (predict_phase && !skip && frame.mode == TM_OK && previous.fc_epoch == frame.fc_epoch &&
        std::isfinite(frame.roll+frame.pitch+frame.psi+frame.rotation) && std::abs(dh) <= 1. &&
        metric_beam_down(frame.roll,frame.pitch) > 0.2) {
        // При подъёме центр наклонного кадра уходит по земле даже без горизонтального движения.
        // Учитываем часть сдвига, так как ФК сравнивает всю область перекрытия.
        const double x = -std::tan(frame.roll)/std::cos(frame.pitch), y = std::tan(frame.pitch);
        const double c = std::cos(frame.rotation-frame.psi), s = std::sin(frame.rotation-frame.psi);
        // У земли колебания высоты ФК могут быть сравнимы с самим перемещением.
        // Включаем поправку плавно между 1,5 и 2,5 м над точкой отсчёта.
        const double lift = 0.8*dh*std::min(1.,std::max(0.,frame.fc_m-1.5));
        offset_x = lift*(x*c-y*s);
        offset_y = lift*(x*s+y*c);
    }
    pending.push_back({frame,have_previous ? previous.t : frame.t,dx,dy,fc,m01_recent_scale(&laser,frame.t),skip,
                       offset_x,offset_y,have_previous && previous.fc_epoch == frame.fc_epoch});
    const auto vertical = project(laser, frame);
    if (height_mode == VERIFIED) check_ground(laser,vertical,frame);
    previous = frame;
    have_previous = true;
    resolve(laser,vertical,frame.t,false,writer);
}

void MetricTrack::finish(Writer writer)
{
    resolve(M01History{},M01History{},0,true,writer);
    position.count = 0;
    have_previous = false;
    measured.clear();
    last_ok_t = NAN;
    tilts.clear();
    ground = {};
    grf_active = total.grf_confirmed = false;
    total.laser_zero_valid = false;
    total.laser_zero_m = NAN;
    height_bias = NAN;
}

/** @brief Проверить непрерывность потока GRF-500 до правой границы шага.
 * @param vertical История проекций луча. @param end Индекс завершающего ответа.
 * @param acquiring При первом захвате нужны три согласованных ответа, затем достаточно пары.
 * @return Пригодность серии, без использования более поздних ответов.
 */
static bool grf_series(const M01History &vertical, size_t end, bool acquiring)
{
    const size_t pairs = acquiring ? 2 : 1;
    if (end < pairs) return false;
    for (size_t i=end-pairs+1; i<=end; ++i) {
        const auto &a=vertical.samples[i-1], &b=vertical.samples[i];
        if (!a.session || b.session!=a.session || b.seq!=a.seq+1 ||
            !(b.t-a.t>=.06 && b.t-a.t<=.6) || a.mm<200 || b.mm<200) return false;
    }
    // Не принимаем за опору одиночный блик. Проверка скачков совпадает с расчётом масштаба.
    return !acquiring || std::isfinite(m01_interval_scale(&vertical,vertical.samples[end-pairs].t,
                                                         vertical.samples[end].t));
}

/** @brief Завершает шаги ровно один раз. Для интерполяции необходим ответ до начала шага.
 * @param[in] laser Сырые измерения. @param[in] vertical Проекция тех же измерений. @param[in] now Время последнего кадра.
 * @param[in] closing Завершить без ожидания. @param[in] writer Получатель результата.
 */
void MetricTrack::resolve(const M01History &laser, const M01History &vertical, double now, bool closing, Writer writer)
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
        const bool need_pair = !s.skip || (!std::isfinite(total.laser_zero_m) && s.begin < s.frame.t);
        if (need_pair && active && !right && !closing && now-left->t <= M01_MAX_GAP_S &&
            laser.samples[laser.count-1].mm > 0) break;

        total.t = s.frame.t;
        total.frame = s.frame.id;
        total.mode = s.frame.mode;
        total.fc_m = s.fc_m;
        total.frame_fc_m = s.frame.fc_m;
        total.recent_laser_m = s.recent_laser_m;
        total.laser_m = s.skip ? NAN : m01_interval_scale(&laser,s.begin,s.frame.t);
        total.laser_vertical_m = m01_interval_scale(&vertical,s.begin,s.frame.t);
        total.h = NAN;
        total.src = "missing";
        total.reason = s.skip;
        const auto *sample = right ? right : left;
        const bool first = s.frame.t == start_t;
        if (!s.same_epoch || (sample && total.laser_session != sample->session)) {
            height_bias = NAN;
            grf_active = false;
        }
        total.laser_session = sample ? sample->session : 0;
        total.laser_seq = sample ? sample->seq : 0;
        double measured_distance = NAN;
        const bool grf = height_mode == GRF_ABSOLUTE;
        if (grf) {
            // Каждое решение относится к своей паре, даже если ответ закрыл сразу пять кадров.
            grf_active = s.same_epoch && left && right && left->session == right->session &&
                grf_series(vertical, right-laser.samples, !grf_active);
            total.grf_confirmed = grf_active && std::isfinite(total.laser_vertical_m);
            if (!grf_active) {
                height_bias = NAN;
                measured.clear();
                last_ok_t = NAN;
            }
        } else if (height_mode == VERIFIED) {
            // Подтверждение не распространяем назад на шаги из очереди.
            total.laser_zero_valid = std::isfinite(ground.m) && s.begin >= ground.t &&
                s.same_epoch && s.frame.fc_epoch == ground.epoch && total.laser_session == ground.session;
            total.laser_zero_m = total.laser_zero_valid ? ground.m : NAN;
        } else if (std::isfinite(total.laser_vertical_m) && !std::isfinite(total.laser_zero_m)) {
            // Совместимость с прежними записями JC02 без выдачи ODOMETRY.
            if (s.frame.t - start_t <= M01_MAX_GAP_S)
                total.laser_zero_m = total.laser_vertical_m;
            else if (std::isfinite(s.fc_m))
                // Дальномер заработал позже: сохраняем уже набранную по ФК высоту.
                total.laser_zero_m = total.laser_vertical_m - s.fc_m;
        }
        const bool use_laser = grf ? total.grf_confirmed : std::isfinite(total.laser_vertical_m) &&
                               (height_mode == VERIFIED || std::isfinite(total.laser_zero_m));
        if (grf && !grf_active) {
            // До захвата масштаба не накапливаем путь по резервной высоте контроллера.
            if (!s.skip) total.reason = "grf_wait";
        } else if (use_laser) {
            // Масштаб изображения зависит от расстояния до поверхности даже при неизвестном нуле.
            total.h = height_mode != LEGACY_JC02 ? total.laser_vertical_m :
                      std::max(0.0, total.laser_vertical_m - total.laser_zero_m);
            total.src = "jc02";
            if (!s.skip) total.reason = height_mode == VERIFIED && !total.laser_zero_valid ?
                                       "laser_no_zero" : "laser_confirmed";
        } else if (height_mode == LEGACY_JC02 && first && sample && sample->mm > 0 &&
                   sample->t <= start_t && start_t - sample->t <= M01_MAX_GAP_S) {
            // Стартовая отметка. Постоянное смещение фиксируем только по подтверждённой паре.
            total.h = 0;
            total.src = "jc02";
        } else {
            const double fallback = first ? s.frame.fc_m : s.fc_m;
            if (std::isfinite(fallback)) {
                total.h = fallback;
                total.src = "fc_relative";
            }
            if (!s.skip)
                total.reason = closing ? "end_of_stream" : right && left ? "laser_rejected" : "laser_unavailable";
        }
        // При отказе JC02 используем изменение высоты ФК от последнего совместного замера.
        if (predict_phase && !s.skip && s.frame.mode == TM_OK && std::isfinite(s.fc_m)) {
            if (use_laser)
                height_bias = total.h-s.fc_m;
            else if (!closing && left && right && total.h > 0.1 && std::isfinite(height_bias)) {
                total.h = std::max(0.1, s.fc_m+height_bias);
                total.src = "fc_corrected";
            }
        }
        total.x = raw_x;
        total.y = raw_y;
        total.step_x=total.step_y=total.end_height=NAN;
        if (!s.skip && std::isfinite(total.h)) {
            const double k = total.h / focal;
            const double dx = s.dx*k-s.offset_x, dy = s.dy*k-s.offset_y;
            total.step_x=dx;
            total.step_y=dy;
            if (s.frame.pose.valid && std::isfinite(s.frame.pose.response))
                total.end_height=m01_exposure_scale(&vertical,s.frame.t);
            total.x += dx;
            total.y += dy;
            measured_distance = std::hypot(dx,dy);
            total.dist += measured_distance;
        }
        if (predict_phase || predict_loss) update_prediction(s);
        raw_x = total.x;
        raw_y = total.y;
        total.integral_x = raw_x;
        total.integral_y = raw_y;
        if (predict_phase) stabilize(s);
        total.current_x = total.x;
        total.current_y = total.y;
        // Ответ лазера может закрыть несколько шагов. У каждого свой вес на момент съёмки.
        if (fit == PHASE && std::isfinite(s.frame.phase_noise)) {
            phase_position_update(position, s.frame.fc_epoch,
                {total.t, raw_x, raw_y, s.frame.phase_noise}, total.x, total.y);
        } else {
            position.count = 0;
            position.age = 0;
        }
        total.mean_age_s = position.age;
        total.pose=s.frame.pose;
        total.measured=std::isfinite(measured_distance);
        if (writer) writer(total);
        pending.pop_front();
    }
}

/** @brief Сохранить метрический OK-шаг или продолжить трек по средней скорости.
 * @param[in] step Завершённый интервал в порядке экспозиций. На первой паре после
 * потери старое пиксельное смещение может охватывать уже спрогнозированный участок. */
void MetricTrack::update_prediction(const Step &step)
{
    const double dt = step.frame.t - step.begin;
    constexpr double max_gap = 0.4; ///< Горизонт серии прогнозов ФК, с.
    constexpr double max_pause = 1.0; ///< Предел одиночной паузы между экспозициями, с.
    // При единичном разрыве перед новой опорой берём только две последние
    // измеренные скорости. На разгоне среднее за десять кадров быстро устаревает.
    const bool pause = predict_phase && step.same_epoch && dt > max_gap && dt <= max_pause &&
                       step.frame.initialized && step.frame.mode == TM_LOST &&
                       step.begin == last_ok_t && measured.size() >= 2;
    if (pause) {
        while (measured.size() > 2) measured.pop_front();
    } else if (predict_phase && (!step.same_epoch || step.frame.t - last_ok_t > max_gap ||
                                 (step.frame.initialized && dt <= 0.2))) {
        measured.clear();
    }
    if (!(dt > 0) || (!predict_phase && (step.frame.initialized || dt > 0.2))) {
        measured.clear();
        return;
    }
    if (!step.skip && step.frame.mode == TM_OK && std::isfinite(total.h)) {
        const double scale = total.h / focal;
        const double dx = step.dx * scale-step.offset_x, dy = step.dy * scale-step.offset_y;
        last_ok_t = step.frame.t;
        if (measured.size() == (predict_phase ? 10u : 5u)) measured.pop_front();
        measured.push_back({dx, dy, std::hypot(dx, dy), dt});
        return;
    }
    const bool recovery = step.frame.mode == TM_OK && step.skip && step.frame.tracked;
    if ((step.frame.mode == TM_LOST || recovery) && !measured.empty() &&
        (!predict_phase || measured.size() >= 2)) {
        MeasuredStep sum{};
        for (const auto &sample : measured) {
            sum.dx += sample.dx;
            sum.dy += sample.dy;
            sum.distance += sample.distance;
            sum.dt += sample.dt;
        }
        const double fraction = dt / sum.dt;
        total.x += sum.dx * fraction;
        total.y += sum.dy * fraction;
        total.dist += sum.distance * fraction;
        total.mode = TM_PRED;
        total.reason = "mean_ok_speed";
    }
    if (pause || step.frame.mode != TM_LOST) measured.clear();
}

/** @brief На прямой оценивает положение на момент последней экспозиции без задержки окна.
 * @param step Завершённый шаг. При разрыве истории начинаем заполнение заново. */
void MetricTrack::stabilize(const Step &step)
{
    const int window=fit==KLT ? 60 : fit==ZNCC ? 64 : capacity;
    if (!step.same_epoch || step.frame.t-step.begin > 1.) filled = 0;
    if (!std::isfinite(step.frame.roll)) {
        filled = 0;
        return;
    }
    const Fix old = fixes[next];
    fixes[next] = {total.t, raw_x, raw_y, total.dist};
    next = (next+1)%window;
    if (filled < window) {
        ++filled;
        return;
    }
    const double length = total.dist-old.dist;
    if (length <= 0.001) return;
    const double ratio = std::hypot(raw_x-old.x,raw_y-old.y)/length;
    if (ratio <= 0.95) return;
    // Аппроксимируем x(t) и y(t) прямыми. Относительное время учитывает пропуски кадров.
    double st=0, stt=0, sx=0, sy=0, stx=0, sty=0;
    for (int i=0;i<window;++i) {
        const Fix &p=fixes[i];
        const double dt = p.t-total.t;
        st += dt;
        stt += dt*dt;
        sx += p.x;
        sy += p.y;
        stx += dt*p.x;
        sty += dt*p.y;
    }
    const double denom = window*stt-st*st;
    if (denom <= 1e-6) return;
    const double weight = std::min(1.,(ratio-0.95)/0.02);
    double dx=(sx*stt-st*stx)/denom-raw_x,dy=(sy*stt-st*sty)/denom-raw_y;
    if (fit==KLT) {
        // Длинная база LK уже усреднила скорость. Подавляем только боковой шум.
        const double x=raw_x-old.x, y=raw_y-old.y;
        const double along=(x*dx+y*dy)/(x*x+y*y);
        dx-=x*along;
        dy-=y*along;
    }
    total.x+=weight*dx;
    total.y+=weight*dy;
}
