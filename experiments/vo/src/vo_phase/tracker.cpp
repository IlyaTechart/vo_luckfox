/**
 * @file tracker.cpp
 * @brief Фазовая одометрия, восстановление по недавней опоре и снимки для отладочного видео.
 */
#include "../vo/capture_id.h"
#include "tracker.h"
#include "../vo_phase/ortho_method.h"
#ifdef VO_PHASE_TRACE
#include "phase_trace.h"
#endif
#ifdef VO_USE_CCORR
#include "../vo_ccorr/ccorr_trace.h"
#endif
#include "sensor_filter.h"
#include "phase_masked.h"
#include "../vo_phase/phase_pyramid.h"
#include "../vo_phase/phase_profile.h"
#if defined(VO_PHASE_ORTHO) && !defined(VO_ORTHO_KLT) && !defined(VO_ORTHO_ZNCC) && !defined(VO_USE_CCORR)
#include "ortho.h"
#define VO_PHASE_PYRAMID 1 ///< Только цели, содержащие реализацию фазовой корреляции с ортокартой.
#endif
#include "feature_grid.h" // Размер сетки для воспроизведения старых points.bin.
#include <limits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <pthread.h>

static TrackerParams tp_{};
static TrackerState st{};
static double focal = 0;
static constexpr double DT_MAX = 0.2; ///< Максимальный интервал между кадрами, с.

TrackerParams *tracker_params() { return &tp_; }
const TrackerState *tracker_state() { return &st; }
void tracker_set_focal(double f) { focal = f; }

static MaskedPhaseState phase_state; ///< Предыдущая малая копия; полного дополнительного кадра нет.
#ifdef VO_PHASE_PYRAMID
#ifdef VO_FIVE
#include "five.h"
static FiveHistory sides; ///< Исследовательский повтор на ПК, одна камера.
#endif
static PhasePyramid pyramid; ///< Только соседняя пара, в кольцо старых опор не входит.
#endif

bool phase_pyramid_enabled(cv::Size full)
{
#ifdef VO_PHASE_PYRAMID
    return tp_.phase_pyramid && ortho_method()==VO_PHASE && phase_ortho_lens.fx>0 &&
           tp_.phase_width==64 && full==cv::Size(1920,1080);
#else
    (void)full;
    return false;
#endif
}

static const int PHASE_ANCHORS = 10; ///< Ёмкость кольца принятых опор.
static const double PHASE_RECOVERY_SECONDS = .2; ///< Предел возраста опоры, с.
static const double PHASE_HINT_SECONDS = .15; ///< Срок доверия скорости после принятого измерения.
/** @brief Опора с известной накопленной позицией в общих пиксельных осях. */
struct PhaseAnchor {
    MaskedPhaseState state; ///< Малая копия и ориентация, независимо от соседней пары.
    double time = -1;       ///< Время опоры; -1 — пустая запись.
    double x = 0, y = 0;    ///< Принятая позиция на момент опоры.
    double quality = 0;    ///< Отклик принятого измерения.
    int capture_id = -1; ///< Номер сохранённой экспозиции в журналах.
    int frame = 0;         ///< Номер кадра внутри текущей фазовой серии.
};
static PhaseAnchor phase_anchors[PHASE_ANCHORS]; ///< Кольцо последних принятых кадров.
static int phase_anchor_write = 0, phase_frame = 0; ///< Индекс записи и счётчик кадров.
static cv::Point2d phase_rate; ///< Скорость камеры в общих пиксельных осях, только по измерениям.
static double phase_rate_time = -1; ///< Время последнего принятого измерения скорости.
static int phase_rate_samples = 0; ///< Для прогноза требуются минимум две принятые оценки.

/** @brief Сбросить кольцо и прогноз, не меняя накопленную позицию. */
static void phase_history_clear(void)
{
    for (int i=0;i<PHASE_ANCHORS;i++) phase_anchors[i]=PhaseAnchor();
    phase_anchor_write=phase_frame=phase_rate_samples=0;
    phase_rate=cv::Point2d(); phase_rate_time=-1;
}

/** @brief Перевести прогноз движения камеры в сдвиг текстуры опорного кадра.
 * @param movement движение в общих осях @param yaw курс опоры @return сдвиг текстуры. */
static cv::Point2d phase_texture_hint(cv::Point2d movement,double yaw)
{
    double c=cos(yaw), s=sin(yaw);
    return cv::Point2d(-c*movement.x-s*movement.y,s*movement.x-c*movement.y);
}

static TiltFilter tilt_filter;      ///< Крен и тангаж в момент последних обработанных кадров.
static double dispatch_time = -1;    ///< Метка предыдущего кадра, для обнаружения разрывов.
static cv::Size dispatch_size;       ///< Размер предыдущего кадра.
static double phase_yaw_offset = 0;  ///< Привязка IMU к общему курсу при включении фазы.

#include "tracker_options.inc"

/** @brief Освободить опорные данные после завершения фоновых задач, сохранив общий путь. */
static void discard_reference(void)
{
#ifdef VO_PHASE_PYRAMID
    pyramid.previous.release();
#ifdef VO_FIVE
    sides.left[0].release();
#endif
#endif
    tilt_filter = TiltFilter{};
    st.vx=st.vy=st.vth=0;
    st.m=Motion(); st.guess=Motion();
    st.points=st.tracked=st.cells=st.added=st.pred_run=st.coarse=st.ok=0;
    st.ms_coarse=st.ms_klt=st.ms_ransac=st.ms_fill=st.ms_fill_bg=0;
    st.mode=TM_LOST; st.phase=PhaseInfo();
    masked_phase_init(phase_state,tp_.phase_width,tp_.phase_response,
                      tp_.phase_overlap,tp_.phase_crop,tp_.required_phase_psr());
    phase_state.imu_axes=tp_.imu_axes;
    phase_state.ccorr_min_peak_gap=tp_.ccorr_min_peak_gap;
    phase_history_clear();
}

void tracker_reset(void)
{
    discard_reference();
    st=TrackerState(); st.mode=TM_LOST; st.noise=-1;
    dispatch_time=-1;
    dispatch_size=cv::Size();
}

/** @brief Сравнить кадр один раз с нужными опорами и обновить путь.
 * @param gray Полная яркость для программной подготовки или пустая при готовой копии.
 * @param full Размер изображения, в пикселях которого выражаются все сдвиги.
 * @param t Время экспозиции. @param imu Углы или nullptr. @param spot Засветка в исходнике.
 * @param scaled Подготовленная яркость либо пустая матрица.
 * @param patch Центральная область Full HD до уменьшения. */
static void update_phase(const cv::Mat &gray, cv::Size full, double t, const ImuSample *imu,
                         cv::Rect spot, const cv::Mat &scaled, const cv::Mat &patch)
{
    st.phase_min_response=NAN;
    st.algorithm=ortho_method();
    const bool valid_imu=imu && imu->valid && focal>0 && std::isfinite(imu->roll) &&
                         std::isfinite(imu->pitch) && std::isfinite(imu->yaw);
    if (!std::isfinite(t)) {
        discard_reference();
        st.initialized=0;
        st.imu=0;
        st.frames_lost++;
        dispatch_time=-1;
        return;
    }
    double dt=dispatch_time>=0 ? t-dispatch_time : 0;
    bool keep_yaw_on_gap=false, epoch_changed=false;
#ifndef VO_USE_CCORR
    const auto &previous_imu=tilt_filter.previous;
    epoch_changed=valid_imu && previous_imu.valid && imu->epoch!=previous_imu.epoch;
    // Снимки до и после паузы принадлежат одному курсу контроллера.
    // Опору изображения отбросим, но ориентация пути продолжает следовать IMU.
    keep_yaw_on_gap=dt>DT_MAX && dispatch_size==full && valid_imu && previous_imu.valid && !epoch_changed;
#endif
    if (dispatch_size!=full || dt<=0 || dt>DT_MAX || epoch_changed) discard_reference();
    const ImuSample filtered=tilt_filter.update(valid_imu ? *imu : ImuSample{},t,tp_.tilt_filter_ms);
    imu=filtered.valid ? &filtered : nullptr;
    dispatch_time=t;
    dispatch_size=full;
    bool imu_changed=phase_state.ready && phase_state.previous_imu!=(int)valid_imu;
    if ((!phase_state.ready || imu_changed) && valid_imu && !keep_yaw_on_gap) phase_yaw_offset=st.psi-imu->yaw;
    double yaw=valid_imu ? imu->yaw+phase_yaw_offset : st.psi;
    if (imu_changed) phase_history_clear();
    phase_frame++;
    bool hint_valid=phase_rate_samples>=2 && phase_rate_time>=0 &&
                    t-phase_rate_time<=PHASE_HINT_SECONDS && dt>0;
    cv::Point2d hint=hint_valid ? phase_texture_hint(phase_rate*dt,phase_state.yaw) : cv::Point2d();
    // При прогнозе за пределами заметного перекрытия используем обычную пару.
    if (fabs(hint.x)>.4*full.width || fabs(hint.y)>.4*full.height) hint=cv::Point2d();
    bool had_gap=phase_rate_time>=0 && t-phase_rate_time>dt+1e-6;
    // На соседних кадрах перенос часто меньше одной ячейки. Берём более
    // длинную базу только в непрерывной серии, с достаточным перекрытием.
    double fraction=1;
    int age=1;
#ifndef VO_USE_CCORR
    if (ortho_method()!=VO_PHASE && hint_valid && !had_gap && !imu_changed && phase_state.ready) {
        const int limit=ortho_method()==VO_KLT ? 6 : 4;
        const PhaseAnchor *selected=nullptr;
        for (const auto &a : phase_anchors) {
            const int n=phase_frame-a.frame;
            if (a.time<0 || n<=age || n>limit || t-a.time>.42) continue;
            if (cv::norm(phase_rate)*(t-a.time)>full.width/8.) continue;
            selected=&a;
            age=n;
        }
        if (selected) {
            phase_state=selected->state;
            phase_state.previous=selected->state.previous.clone();
            hint=phase_texture_hint(phase_rate*(t-selected->time),phase_state.yaw);
            fraction=dt/(t-selected->time);
        }
    }
#endif
    MaskedPhaseResult result;
#ifdef VO_PHASE_PYRAMID
    const cv::Matx33d previous_r=phase_state.previous_r;
#endif
    double ms=masked_phase_update(phase_state,gray,focal,valid_imu,
                                  valid_imu?imu->roll:0,valid_imu?imu->pitch:0,yaw,result,0,hint,spot,scaled,full);
    // Окна перекрываются. Интегрируем среднюю скорость только за последний шаг.
    result.delta*=fraction;
    hint*=fraction;
#ifdef VO_USE_CCORR
    ccorr_trace_attempt(result, trace_previous_id, dt, false, tp_.phase_overlap, tp_.phase_crop);
#elif defined(VO_PHASE_TRACE)
    phase_trace_attempt("pair",trace_previous_id,dt,hint,result,phase_state);
#endif
    int recovered=0, span=age;
    double measured_dt=dt, origin_x=st.X, origin_y=st.Y;
    if (result.ready && (!result.accepted || had_gap)) {
        int best=-1;
        double best_score=-1;
        cv::Point2d best_hint;
        // Дешёвый выбор опоры без FFT: возраст, качество и ожидаемое перекрытие.
        for (int i=0;i<PHASE_ANCHORS;i++) {
            const PhaseAnchor &a=phase_anchors[i];
            double age=t-a.time;
            if (a.time<0 || age<=0 || age>PHASE_RECOVERY_SECONDS+1e-9 ||
                a.state.previous_imu!=(int)valid_imu) continue;
            bool same_pair=phase_frame-a.frame==1;
            // Можно повторить соседнюю пару без неудачной подсказки, но не дважды одинаковую.
            if (age==1 && same_pair && (result.accepted || (hint.x==0 && hint.y==0))) continue;
            cv::Point2d guess;
            if (hint_valid && !same_pair) {
                cv::Point2d target(st.X,st.Y);
                target+=phase_rate*(t-phase_rate_time);
                guess=phase_texture_hint(target-cv::Point2d(a.x,a.y),a.state.yaw);
            }
            double overlap=std::max(0.,1-fabs(guess.x)/full.width)*std::max(0.,1-fabs(guess.y)/full.height);
            if (overlap<tp_.phase_overlap) continue;
            double score=overlap*std::max(.05,a.quality)/(1+age*30);
            if (score>best_score) { best=i; best_score=score; best_hint=guess; }
        }
        if (best>=0) {
            const PhaseAnchor &a=phase_anchors[best];
            MaskedPhaseState trial=a.state;
            trial.previous=a.state.previous.clone();
            MaskedPhaseResult bridge;
            ms+=masked_phase_update(trial,gray,focal,valid_imu,
                                    valid_imu?imu->roll:0,valid_imu?imu->pitch:0,yaw,bridge,0,best_hint,spot,scaled,full);
#ifdef VO_USE_CCORR
            ccorr_trace_attempt(bridge, a.capture_id, t-a.time, true, tp_.phase_overlap, tp_.phase_crop);
#elif defined(VO_PHASE_TRACE)
            phase_trace_attempt("retry",a.capture_id,t-a.time,best_hint,bridge,trial);
#endif
            if (bridge.ready && bridge.accepted) {
                result=bridge; recovered=1; span=phase_frame-a.frame; measured_dt=t-a.time;
                origin_x=a.x; origin_y=a.y;
            }
        }
    }
#ifndef VO_USE_CCORR
#ifdef VO_PHASE_TRACE
    double forecast_error=NAN, disagreement=NAN;
    const char *decision=!result.ready?"init":result.accepted?"accepted":"rejected";
#endif
    // Независимая опора проверяет конечную позицию, даже если основной пик принят.
    if (result.accepted && hint_valid) {
        double pixel = full.width / double(tp_.phase_width);
        auto camera_step = [](const MaskedPhaseResult &r) {
            double c = cos(r.reference_yaw), s = sin(r.reference_yaw);
            return cv::Point2d(-c*r.delta.x+s*r.delta.y, -s*r.delta.x-c*r.delta.y);
        };
        cv::Point2d target = cv::Point2d(origin_x,origin_y) + camera_step(result);
        cv::Point2d forecast = cv::Point2d(st.X,st.Y) + phase_rate*(t-phase_rate_time);
        const double error = cv::norm(target-forecast);
#ifdef VO_PHASE_TRACE
        forecast_error=error;
#endif
        if (error > 2*pixel) {
            const PhaseAnchor *other = nullptr;
            for (const auto &a : phase_anchors) {
                int age = phase_frame-a.frame;
                if (a.time < 0 || age < 2 || age == span || t-a.time > PHASE_RECOVERY_SECONDS ||
                    a.state.previous_imu != int(valid_imu)) continue;
                if (!other || a.time > other->time) other = &a;
            }
#ifdef VO_PHASE_TRACE
            decision="no_independent_anchor";
#endif
            result.accepted = false;
            if (other) {
                MaskedPhaseState trial = other->state;
                trial.previous = trial.previous.clone();
                MaskedPhaseResult independent;
                // Без подсказки скорости: не навязываем второй паре спорный перенос.
                ms += masked_phase_update(trial,gray,focal,valid_imu,
                    valid_imu?imu->roll:0,valid_imu?imu->pitch:0,yaw,independent,0,{},spot,scaled,full);
                cv::Point2d second = cv::Point2d(other->x,other->y) + camera_step(independent);
                const double distance = independent.accepted ? cv::norm(second-target) : NAN;
                result.accepted = independent.accepted && distance <= pixel;
#ifdef VO_PHASE_TRACE
                phase_trace_attempt("recheck",other->capture_id,t-other->time,{},independent,trial);
                disagreement=distance;
                decision=!independent.accepted?"recheck_rejected":result.accepted?"confirmed":"disagreement";
#endif
            }
        }
    }
#endif
#ifdef VO_PHASE_TRACE
    phase_trace_finish(decision,result.accepted?(recovered?"retry":"pair"):"",forecast_error,disagreement);
#endif
#ifdef VO_PHASE_PYRAMID
    // Уточняем после выбора опоры, до обновления скорости и координат.
    if (phase_pyramid_enabled(full) && patch.size()==PHASE_PATCH.size() && patch.type()==CV_8UC1) {
        const auto begin=cv::getTickCount();
        if (valid_imu && result.accepted && !recovered && span==1) {
#ifdef VO_FIVE
            const cv::Point2d coarse=result.delta;
            const bool center=phase_refine(pyramid,patch,spot,previous_r,phase_state.previous_r,focal,result);
            if (!five_strip.empty() && !sides.left[0].empty())
                five_update(sides,spot,previous_r,phase_state.previous_r,focal,coarse,center,result);
#else
            phase_refine(pyramid,patch,spot,previous_r,phase_state.previous_r,focal,result);
#endif
        }
#ifdef VO_FIVE
        if (!five_strip.empty()) {
            for (int i=0;i<5;i++) {
                const cv::Mat field=five_patch(i);
                field(PHASE_CENTER).copyTo(sides.left[i]);
                if (five_stage>=11) {
                    field(cv::Rect(28,68,24,20)).copyTo(sides.check[i][0]);
                    field(cv::Rect(132,68,24,20)).copyTo(sides.check[i][1]);
                }
            }
            sides.spot=spot;
        }
#endif
        patch(PHASE_CENTER).copyTo(pyramid.previous);
        pyramid.spot=spot;
        const double extra=(cv::getTickCount()-begin)*1000/cv::getTickFrequency();
        ms+=extra;
        if (phase_profile_enabled()) phase_profile().fft+=extra;
    } else {
        // Пакеты без центра нельзя связывать с более старым окном.
        pyramid.previous.release();
#ifdef VO_FIVE
        sides.left[0].release();
#endif
    }
#else
    (void)patch;
#endif
    st.guess.dx=hint.x; st.guess.dy=hint.y;
    st.phase_min_response=result.min_response;
    st.phase={result.ready,(float)result.delta.x,(float)result.delta.y,(float)result.response,
              (float)result.overlap,(float)result.crop,(float)result.psr,(float)ms,(float)result.reference_yaw};
    st.m=Motion(); st.m.dx=result.delta.x; st.m.dy=result.delta.y;
    st.initialized=!result.ready; st.imu=valid_imu; st.dt=dt;
    st.noise=-1; // Анализатор условий в фазовом режиме не запускался.
    st.ok=result.accepted; st.mode=st.ok?TM_OK:TM_LOST;
    st.vx=st.vy=st.vth=0; st.psi=yaw;
    if (st.algorithm==VO_CCORR)
        st.ref_why=st.initialized?"ccorr-init":recovered?"ccorr-recov":"ccorr-pair";
    else if (st.algorithm==VO_KLT)
        st.ref_why=st.initialized?"lk-init":recovered?"lk-recov":"lk-pair";
    else st.ref_why=st.initialized?"phase-init":recovered?"phase-recov":"phase-pair";
    st.ref_age=span;
    if (st.initialized) st.refs++;
    if (st.ok) {
        double c=cos(result.reference_yaw), s=sin(result.reference_yaw);
        // Опора может быть старше уже учтённого движения: ставим целевую позицию,
        // а не прибавляем весь мост к текущей позиции второй раз.
        st.X=origin_x-(c*result.delta.x-s*result.delta.y);
        st.Y=origin_y-(s*result.delta.x+c*result.delta.y);
        if (measured_dt>0) {
            phase_rate=cv::Point2d(st.X-origin_x,st.Y-origin_y)*(1/measured_dt);
            phase_rate_time=t; phase_rate_samples++;
        }
        if (measured_dt>0) { st.vx=result.delta.x/measured_dt; st.vy=result.delta.y/measured_dt; }
        st.frames_ok++;
    } else st.frames_lost++;
    if (st.ok || st.initialized) {
        // copyTo внутри следующей корреляции не должен перезаписать сохранённую опору.
        PhaseAnchor &a=phase_anchors[phase_anchor_write];
        a.state=phase_state; a.state.previous=phase_state.previous.clone();
        a.time=t; a.x=st.X; a.y=st.Y; a.frame=phase_frame; a.capture_id=trace_capture_id;
        a.quality=st.ok?result.response:.05;
        phase_anchor_write=(phase_anchor_write+1)%PHASE_ANCHORS;
    }
}

void tracker_update(const cv::Mat &gray, int, double t, const ImuSample *imu, double, cv::Rect spot, const cv::Mat &scaled)
{
    const cv::Mat patch=phase_pyramid_enabled(gray.size()) ? gray(PHASE_PATCH) : cv::Mat();
    update_phase(gray, gray.size(), t, imu, spot, scaled, patch);
}

void phase_update_prepared(const cv::Mat &copy, cv::Size full, double t, const ImuSample *imu,
                           cv::Rect spot, const cv::Mat &patch)
{
    update_phase({}, full, t, imu, spot, copy, patch);
}

// ---- Снимок для рисования из другого потока ----
static pthread_mutex_t      snap_mtx = PTHREAD_MUTEX_INITIALIZER;  ///< защищает снимок
static std::vector<TrackerDrawPoint> snap_rp;   ///< точки на момент tracker_snapshot()
static TrackerState         snap_st;    ///< состояние на момент tracker_snapshot()

void tracker_snapshot(void)
{
    pthread_mutex_lock(&snap_mtx);
    snap_rp.clear();
    snap_st = st;
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_get_snapshot(TrackerState &s, std::vector<TrackerDrawPoint> &pts)
{
    pthread_mutex_lock(&snap_mtx);
    s = snap_st;
    pts = snap_rp;
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_set_snapshot(const TrackerState &s, const std::vector<TrackerDrawPoint> &pts)
{
    pthread_mutex_lock(&snap_mtx);
    snap_st = s;
    snap_rp = pts;
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_draw(Overlay &ov)
{
    pthread_mutex_lock(&snap_mtx);
    const std::vector<TrackerDrawPoint> &rp = snap_rp;      // рисуем снимок, а не живые точки
    int t = ov.y.cols >= 1280 ? 2 : 1;              // толщина линий
    int r = ov.y.cols / 240;                        // радиус точки: 8 px на 1920
    float w = ov.y.cols / ov.scale, h = ov.y.rows / ov.scale;   // размер кадра алгоритма

    if (snap_st.algorithm==ortho_method()) {
        // Вектор движения камеры в осях предыдущего кадра: противоположен сдвигу текстуры.
        if (snap_st.phase.ready && !snap_st.no_height) {
            cv::Point2f a(w/2,h/2), d(-snap_st.phase.dx,-snap_st.phase.dy);
            const float length = cv::norm(d);
            if (snap_st.ok && length > 0) {
                const cv::Point2f direction = d / length;
                const float shaft = std::min(length, 0.35f * std::min(w, h));
                const cv::Point2f tip = a + direction * shaft;
                ov_line(ov, a, tip, OV_YELLOW, t);
                if (shaft * ov.scale > 1) {
                    // Наконечник короткой стрелки должен оставаться перед центром кадра.
                    const float head = std::min(8.0f, shaft * 0.4f);
                    const cv::Point2f base = tip - direction * head;
                    const cv::Point2f side(-direction.y * head * 0.5f, direction.x * head * 0.5f);
                    ov_line(ov, tip, base + side, OV_YELLOW, t);
                    ov_line(ov, tip, base - side, OV_YELLOW, t);
                }
            }
            ov_circle(ov,a,3,OV_WHITE,1);
        }
        pthread_mutex_unlock(&snap_mtx);
        return;
    }

    // Сетка — тонкие белые линии.
    for (int c = 1; c < GRID_COLS; c++)
        ov_line(ov, cv::Point2f(w * c / GRID_COLS, 0), cv::Point2f(w * c / GRID_COLS, h), OV_WHITE, 1);
    for (int c = 1; c < GRID_ROWS; c++)
        ov_line(ov, cv::Point2f(0, h * c / GRID_ROWS), cv::Point2f(w, h * c / GRID_ROWS), OV_WHITE, 1);

    // Точки: зелёные — согласные, красные — найдены, но несогласны, белые маленькие — на этом
    // кадре не найдены (нарисованы там, где должны быть по оценке движения). За точкой — её хвост:
    // где она была последние TRAIL_LEN кадров (жёлтая ломаная).
    for (size_t i = 0; i < rp.size(); i++) {
        const std::vector<cv::Point2f> &tr = rp[i].trail;
        for (size_t j = 1; j < tr.size(); j++)
            ov_line(ov, tr[j - 1], tr[j], OV_YELLOW, t);
        if (rp[i].found)
            ov_circle(ov, rp[i].q, r, rp[i].inl ? OV_GREEN : OV_RED, t);
        else
            ov_circle(ov, rp[i].q, r / 2, OV_WHITE, 1);
    }
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_text(Overlay &ov, int first)
{
    static const char *mode_name[] = { "OK", "PRED", "LOST" };
    static const OvColor mode_color[] = { OV_GREEN, OV_YELLOW, OV_RED };
    pthread_mutex_lock(&snap_mtx);
    TrackerState st = snap_st;                      // пишем снимок, а не живое состояние
    pthread_mutex_unlock(&snap_mtx);
    char text[128];
    if (st.algorithm==ortho_method()) {
        snprintf(text,sizeof(text),"%s %s  IMU %s  %.2f ms",st.algorithm==VO_CCORR?"ZNCC":st.algorithm==VO_KLT?"LK":"PHASE",st.no_height?"NO_HEIGHT":st.initialized?"INIT":st.ok?(st.ref_age>1?"RECOVERED":"OK"):"LOST",st.imu?"ON":"OFF",st.phase.ms);
        ov_text(ov,first,text,st.ok?OV_GREEN:OV_RED);
        snprintf(text,sizeof(text),"texture dx %+.2f dy %+.2f px | camera arrow = -texture",st.phase.dx,st.phase.dy);
        ov_text(ov,first+1,text,OV_WHITE);
        snprintf(text,sizeof(text),"response %.3f  overlap %.2f  crop %.2f  PSR %.1f",st.phase.response,st.phase.overlap,st.phase.crop,st.phase.psr);
        ov_text(ov,first+2,text,OV_GREEN);
        snprintf(text,sizeof(text),"path X %+.1f Y %+.1f px  psi %+.2f deg",st.X,st.Y,st.psi*180/M_PI);
        ov_text(ov,first+3,text,OV_YELLOW);
        snprintf(text,sizeof(text),"ok %d pred %d lost %d | %s span %d",st.frames_ok,st.frames_pred,st.frames_lost,
                 st.ok?"accepted": "no displacement",st.ref_age);
        ov_text(ov,first+4,text,OV_WHITE);
        return;
    }
    snprintf(text, sizeof(text), "pts %d  klt %d  inl %d  cells %d  %s  (v %+.0f %+.0f px/s)",
             st.points, st.tracked, st.m.inliers, st.cells,
             st.no_height?"NO_HEIGHT":st.initialized?"INIT":mode_name[st.mode], st.vx, st.vy);
    ov_text(ov, first, text, mode_color[st.mode]);
    static const char *coarse_name[] = { "-", "ok", "fail" };
    snprintf(text, sizeof(text), "ref->cur dx %+.2f dy %+.2f rot %+.3f rms %.2f | guess %+.0f %+.0f | coarse %s %.1fms",
             st.m.dx, st.m.dy, st.m.theta * 180 / M_PI, st.m.rms, st.guess.dx, st.guess.dy,
             coarse_name[st.coarse], st.ms_coarse);
    ov_text(ov, first + 1, text, OV_GREEN);
    snprintf(text, sizeof(text), "path X %+.1f  Y %+.1f px  psi %+.2f deg  (ok %d, pred %d, lost %d)",
             st.X, st.Y, st.psi * 180 / M_PI, st.frames_ok, st.frames_pred, st.frames_lost);
    ov_text(ov, first + 2, text, OV_YELLOW);
    snprintf(text, sizeof(text), "ref #%d age %d (%s)  klt %.1f  ransac %.1f  fill %.1f (bg %.1f) ms  new %d",
             st.refs, st.ref_age, st.ref_why ? st.ref_why : "-", st.ms_klt, st.ms_ransac, st.ms_fill, st.ms_fill_bg,
             st.added);
    ov_text(ov, first + 3, text, OV_WHITE);
    snprintf(text, sizeof(text), "points search: feig %.2g  fdw %d  (auto: %s) | noise %.1f",
             st.feig, st.fdw, st.tune, st.noise);
    ov_text(ov, first + 4, text, OV_WHITE);
}
