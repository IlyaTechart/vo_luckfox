/** @file klt_cpu_only.cpp
 * @brief Защита ПК-повтора исходного KLT от случайного перехода в аппаратную ветку.
 * При пустом lk_full допустим только программный путь OpenCV.
 */
#include "rve_lk.h"
#include "rve_corners.h"
#include "rga_prep.h"
#include <cstdlib>
/** @brief На ПК нет аппаратной очереди для закрытия. */
void rve_corners_close() {}
/** @brief Обращения к RVE на ПК являются ошибкой стенда. */
bool rve_corners(int,cv::Size,cv::Size,cv::Mat&,std::vector<cv::Point>&) { std::abort(); }
/** @brief DMA на ПК недоступен. */
int rga_scale_gray(int,int,int,int,int,int) { std::abort(); }
/** @brief Аппаратная ячейка на ПК недоступна. */
int rve_lk_slot_fd(RveLk*,int) { std::abort(); }
/** @brief Аппаратная ячейка на ПК недоступна. */
int rve_lk_slot_read_fd(RveLk*,int) { std::abort(); }
/** @brief На ПК трекер должен использовать calcOpticalFlowPyrLK. */
int rve_lk_track(RveLk*,int,int,const std::vector<cv::Point2f>&,cv::Point,
                 std::vector<cv::Point2f>&,std::vector<unsigned char>&) { std::abort(); }
