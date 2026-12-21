/** @file phase_trace.cpp
 * @brief Покадровая диагностика фазовой корреляции при запуске vo -vo-mode phase -rec DIR.
 */
#include "../record/flight_codec.h"
#include "../record/record_io.h"
#include "../vo/capture_id.h"
#include "phase_trace.h"
#include <cstdio>
#include <cerrno>
#include <cmath>
#include <string>
#include <unistd.h>

static FILE *file; ///< Файл текущего сеанса.
static int count; ///< Номер кадра и число попыток.
static int lengths[3]; ///< Бинарная строка может содержать нулевые байты.
static char rows[3][768]; ///< Соседняя пара, восстановление и независимая проверка.
static double contrast_a, contrast_b, second; ///< Контраст пары и боковой максимум.
static cv::Point first_xy, second_xy; ///< Координаты в нецентрированном массиве FFT.

/** @brief Очистить диагностику перед следующим сравнением. */
static void clear_peaks()
{
    contrast_a = contrast_b = second = NAN;
    first_xy = second_xy = {-1,-1};
}

bool phase_trace_open(const char *dir)
{
    file = record_open((std::string(dir)+"/phase_attempts.csv").c_str(),"w");
    if (!file) { perror("phase_attempts.csv"); return false; }
    return fputs("frame,ref_frame,dt_ms,attempt,reason,roi_w,roi_h,overlap,crop,ref_sigma,cur_sigma,"
                 "peak_x,peak_y,second_x,second_y,best,second,gap,psr,min_response,min_psr,"
                 "hint_dx,hint_dy,residual_dx,residual_dy,dx,dy,imu,droll_deg,dpitch_deg,dyaw_deg,"
                 "forecast_error_px,disagreement_px,selected,decision\n",file)>=0;
}

void phase_trace_frame(int frame)
{
    trace_set_capture(frame);
    count = 0;
    clear_peaks();
}

void phase_trace_contrast(double a, double b)
{
    contrast_a = a;
    contrast_b = b;
}

void phase_trace_peaks(const cv::Mat &map, cv::Point peak)
{
    if (!file) return;
    first_xy = peak;
    second = -INFINITY;
    for (int y=0; y<map.rows; ++y) {
        const float *row = map.ptr<float>(y);
        int dy = std::abs(y-peak.y);
        for (int x=0; x<map.cols; ++x) {
            int dx = std::abs(x-peak.x);
            if (std::min(dx,map.cols-dx)<=2 && std::min(dy,map.rows-dy)<=2) continue;
            if (row[x]>second) { second=row[x]; second_xy={x,y}; }
        }
    }
}

void phase_trace_attempt(const char *type, int ref_id, double dt, cv::Point2d hint,
                         const MaskedPhaseResult &r, const MaskedPhaseState &state)
{
    if (!file) return;
    const bool measured = first_xy.x >= 0;
    const char *reason = "accepted";
    if (!r.ready) reason = "init";
    else if (r.overlap < state.min_overlap) reason = "low_overlap";
    else if (r.crop < state.min_crop) reason = "small_crop";
    else if (r.roi.width < 8 || r.roi.height < 8) reason = "small_roi";
    else if (!measured) reason = "flat";
    else if (r.response <= 0 || r.response < state.min_response) reason = "low_response";
    else if (r.psr < state.min_psr) reason = "low_psr";
    if (count >= 3) return;
    lengths[count] = LOG_PACK(rows[count],Phase,
        trace_capture_id,r.ready?ref_id:-1,r.ready?dt*1000:NAN,type,reason,r.roi.width,r.roi.height,
        r.overlap,r.crop,contrast_a,contrast_b,first_xy.x,first_xy.y,second_xy.x,second_xy.y,
        measured?r.response:NAN,second,r.response-second,measured?r.psr:NAN,state.min_response,state.min_psr,
        hint.x,hint.y,measured?r.delta.x-hint.x:NAN,measured?r.delta.y-hint.y:NAN,
        measured?r.delta.x:NAN,measured?r.delta.y:NAN,state.previous_imu,
        r.trace_angles[0],r.trace_angles[1],r.trace_angles[2]);
    ++count;
    clear_peaks();
}

void phase_trace_finish(const char *decision, const char *selected, double error, double disagreement)
{
    if (!file) return;
    for (int i=0; i<count; ++i) {
        if (lengths[i] < 0 || (size_t)lengths[i] >= sizeof(rows[i])) {
#ifdef VO_RECORD_IO
            record_fail(EOVERFLOW);
#endif
            continue;
        }
        fwrite(rows[i],1,lengths[i],file);
        LOG_ROW(file,Decision,error,disagreement,selected,decision);
    }
    count = 0;
}

bool phase_trace_flush()
{
    return !file || (record_flush(file)==0);
}

bool phase_trace_close()
{
    if (!file) return true;
    bool ok = phase_trace_flush();
    if (fclose(file)) ok = false;
    file = nullptr;
    return ok;
}
