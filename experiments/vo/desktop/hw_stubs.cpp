/**
 * @file hw_stubs.cpp
 * @brief Заглушки аппаратных функций платы (RVE, RGA) для сборки на ПК.
 *
 * Трекер (src/vo/tracker.cpp) умеет считать KLT и на RVE, и на OpenCV. На ПК ему передаётся
 * tracker_use_rve(NULL, NULL), поэтому до этих функций дело не доходит, — они нужны только
 * для того, чтобы программа собралась (компоновщик ищет все упомянутые функции).
 */
#include <stdio.h>
#include "rve_lk.h"
#include "rga_prep.h"

int rve_lk_slot_fd(RveLk *, int)
{
    return -1;
}

int rve_lk_track(RveLk *, int, int, const std::vector<cv::Point2f> &pts, cv::Point,
                 std::vector<cv::Point2f> &next, std::vector<unsigned char> &status)
{
    next = pts;
    status.assign(pts.size(), 0);
    return -1;
}

int rga_scale_gray(int, int, int, int, int, int)
{
    return -1;
}
