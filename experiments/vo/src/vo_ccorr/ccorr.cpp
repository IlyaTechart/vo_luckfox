/** @file ccorr.cpp
 * @brief Поиск переноса текстуры на CPU через OpenCV, режим vo -vo-mode ccorr. */
#include "../record/flight_codec.h"
#include "../record/record_io.h"
#include "../vo/capture_id.h"
#include "ccorr.h"
#include "ccorr_trace.h"
#include <cstdio>
#include <cmath>
#include <unistd.h>
#include "phase_masked.h"
#include <algorithm>
#include <opencv2/imgproc.hpp>

/** @brief Частичные показатели одной попытки. NaN означает, что проверка ещё не выполнялась. */
struct Attempt {
    const char *reason = nullptr; ///< Первая проверка, остановившая поиск.
    double sx = NAN, sy = NAN; ///< Контраст шаблона и найденного окна.
    double x = NAN, y = NAN; ///< Положение пика на карте.
    double best = NAN, second = NAN, psr = NAN; ///< Отклики и превышение над боковым фоном.
};
static FILE *trace_file; ///< Журнал сеанса записи, используется в потоке трекера.
static Attempt attempt; ///< Данные текущей попытки в потоке трекера.

bool ccorr_trace_open(const char *directory)
{
    trace_file = record_open((std::string(directory) + "/ccorr.csv").c_str(), "w");
    if (!trace_file) { perror("ccorr.csv"); return false; }
    fputs("frame,ref_frame,dt_ms,attempt,reason,roi_w,roi_h,overlap,crop,template_sigma,match_sigma,peak_x,peak_y,best,second,gap,psr,dx,dy\n", trace_file);
    return true;
}

void ccorr_trace_frame(int frame) { trace_set_capture(frame); }
void ccorr_trace_flush() { if (trace_file) { record_flush(trace_file); } }
void ccorr_trace_close() { if (trace_file) { ccorr_trace_flush(); fclose(trace_file); trace_file = nullptr; } }

void ccorr_trace_attempt(const MaskedPhaseResult &r, int ref_id, double dt, bool retry,
                         double min_overlap, double min_crop)
{
    if (!trace_file) return;
    LOG_ROW(trace_file,Corr, trace_capture_id);
    if (r.ready) LOG_ROW(trace_file,Reference, ref_id, dt*1000);
    else fputc(',', trace_file);
    const char *reason = attempt.reason;
    if (!r.ready) reason = "init";
    else if (!reason) {
        if (r.overlap < min_overlap) reason = "low_overlap";
        else if (r.crop < min_crop) reason = "small_crop";
        else reason = "small_roi";
    }
    LOG_ROW(trace_file,Attempt, retry ? "retry" : "pair", reason, r.roi.width, r.roi.height);
    for (double value : {r.ready ? r.overlap : NAN, r.ready ? r.crop : NAN,
                         attempt.sx, attempt.sy, attempt.x, attempt.y, attempt.best,
                         attempt.second, attempt.best-attempt.second, attempt.psr,
                         r.accepted ? r.delta.x : NAN, r.accepted ? r.delta.y : NAN}) {
        fputc(',', trace_file);
        if (std::isfinite(value)) LOG_ROW(trace_file,Value, value);
    }
    fputc('\n', trace_file);
    attempt = Attempt{};
}

/** @brief Уточнить вершину параболы по соседям целочисленного максимума.
 * @param before Отклик слева или сверху.
 * @param center Отклик в максимуме.
 * @param after Отклик справа или снизу.
 * @return Поправка вдоль одной оси в пикселях малой копии. */
static double refine_peak(double before, double center, double after)
{
    const double curvature = 2.0 * (before + after - 2.0 * center);
    if (curvature >= -1e-9) return 0;
    return std::clamp((before - after) / curvature, -0.5, 0.5);
}

bool ccorr_compare(const cv::Mat &previous, const cv::Mat &current, double scale_x,
                   double scale_y, MaskedPhaseResult &result, bool debug, double min_peak_gap)
{
    Attempt local;
    auto finish = [&](const char *reason, bool ok = false) {
        if (trace_file) { local.reason = reason; attempt = local; }
        return ok;
    };
    result.delta = {};
    result.response = result.psr = 0;
    result.min_response = 0.70;
    result.peak.release();
    if (previous.type() != CV_8UC1 || current.type() != CV_8UC1 ||
        previous.size() != current.size()) return finish("input");

    // Равные поля по обе стороны сохраняют центр и при нечётной ширине ROI.
    const cv::Point origin(previous.cols / 4, previous.rows / 4);
    const cv::Rect box(origin, cv::Point(previous.cols, previous.rows) - origin);
    if (box.width < 8 || box.height < 8) return finish("small_template");
    const cv::Mat pattern = previous(box);
    cv::Scalar sigma;
    cv::meanStdDev(pattern, cv::noArray(), sigma);
    local.sx = sigma[0];
    if (sigma[0] < 2.0) return finish("flat_template");

    cv::Mat scores;
    cv::matchTemplate(current, pattern, scores, cv::TM_CCOEFF_NORMED);
    cv::Point peak;
    cv::minMaxLoc(scores, nullptr, &result.response, nullptr, &peak);
    local.best = result.response;
    local.x = peak.x;
    local.y = peak.y;
    if (debug) {
        cv::Mat gray;
        scores.convertTo(gray, CV_8U, 127.5, 127.5);
        cv::applyColorMap(gray, result.peak, cv::COLORMAP_JET);
        cv::circle(result.peak, peak, 2, cv::Scalar(0, 255, 0));
    }
    // На краю неизвестно, где лежит максимум за пределами поиска.
    if (result.response < result.min_response) return finish("low_response");
    if (peak.x == 0 || peak.x == scores.cols - 1 ||
        peak.y == 0 || peak.y == scores.rows - 1) return finish("edge");
    cv::meanStdDev(current(cv::Rect(peak, box.size())), cv::noArray(), sigma);
    local.sy = sigma[0];
    if (sigma[0] < 2.0) return finish("flat_match");

    // Соседние отсчёты той же вершины исключаем из оценки бокового фона.
    cv::Mat mask(scores.size(), CV_8U, cv::Scalar(255));
    const cv::Rect excluded(peak.x - 2, peak.y - 2, 5, 5);
    mask(excluded & cv::Rect(cv::Point(), scores.size())).setTo(0);
    double runner_up;
    cv::Scalar mean, deviation;
    cv::minMaxLoc(scores, nullptr, &runner_up, nullptr, nullptr, mask);
    cv::meanStdDev(scores, mean, deviation, mask);
    if (deviation[0] > 1e-9) result.psr = (result.response - mean[0]) / deviation[0];
    local.second = runner_up;
    local.psr = result.psr;
    if (result.response - runner_up < min_peak_gap) return finish("small_gap");

    const float *row = scores.ptr<float>(peak.y);
    const double x = refine_peak(row[peak.x - 1], result.response, row[peak.x + 1]);
    const double y = refine_peak(scores.at<float>(peak.y - 1, peak.x), result.response,
                                 scores.at<float>(peak.y + 1, peak.x));
    result.delta.x = (peak.x - origin.x + x) * scale_x;
    result.delta.y = (peak.y - origin.y + y) * scale_y;
    return finish("ok", true);
}
