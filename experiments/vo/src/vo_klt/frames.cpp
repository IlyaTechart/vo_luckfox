/** @file frames.cpp
 * @brief Полная и грубая пирамиды бортового KLT. RGA пишет в свободную ячейку RVE. */
#include "tracker_frames.h"
#include "klt.h"
#include "feature_grid.h"
#include "rve_lk.h"
#include <climits>
#include <cmath>
#include <cstdlib>

static RveLk *full, *coarse; ///< Принадлежат процессу до завершения фонового поиска.
static int slot = -1;        ///< -1 при работе OpenCV на CPU.
const char *engine_name() { return "klt"; }

bool engine_open(cv::Size size, bool cpu)
{
    if (cpu) return true;
    full = rve_lk_open(size.width, size.height, true, klt_params()->dual_ref);
    if (!full) return false;
    if (size.width >= 960) {
        coarse = rve_lk_open(size.width/6, size.height/6);
        if (!coarse) return false;
    }
    tracker_use_rve(full, coarse);
    return true;
}
int engine_next_fd()
{
    slot = tracker_next_slot();
    return rve_lk_slot_fd(full, slot);
}
cv::Mat engine_gray() { return rve_lk_slot_mat(full, slot); }
void engine_prepare(int, const cv::Mat &) {}
void engine_update(const cv::Mat &gray, double t, const ImuSample *imu, cv::Rect spot)
{
    tracker_update(gray, slot, t, imu, NAN, spot);
}
void engine_close()
{
    tracker_stop_fill();
    tracker_use_rve(nullptr, nullptr);
    rve_lk_close(coarse);
    rve_lk_close(full);
    coarse = full = nullptr;
    slot = -1;
}

int engine_option(const std::string &key, const char *value)
{
    if (key == "klt-lens") return klt_lens_parse(value, klt_params()->lens) ? 1 : -1;
    FeatureParams *fp = features_params();
    KltParams *tp = klt_params();
    char *end;
    double v = strtod(value, &end);
    bool number = *value && !*end && std::isfinite(v) && v >= 0 && v <= INT_MAX;
    bool integer = number && v == floor(v);
    if (key == "fdw" && integer && v >= 1) fp->detect_w = v;
    else if (key == "fq" && number && v <= 1) fp->quality = v;
    else if (key == "fcq" && number && v <= 1) fp->cell_quality = v;
    else if (key == "feig" && number) fp->min_eig = v;
    else if (key == "fedge" && number && v <= 1) fp->edge_ratio = v;
    else if ((key == "rotmax" || key == "rot-max") && number) tp->rot_max_deg = v;
    else if ((key == "minkeep" || key == "min-keep") && integer) tp->min_keep = v;
    else if ((key == "shiftfrac" || key == "shift-frac") && number && v <= 1) tp->shift_frac = v;
    else if (key == "klt-dual-ref" && integer && v <= 1) tp->dual_ref = v != 0;
    else if (key == "fill-async" && integer && v <= 1) tp->fill_async = v;
    else if (key == "auto-tune" && integer && v <= 1) tp->auto_tune = v;
    else if (key == "mav-heading" && integer && v <= 1) tp->heading_imu = v;
    else if (key == "rve-mineig" && integer && v <= 65535) rve_lk_set_min_eig(v);
    else return -1;
    return 1;
}
