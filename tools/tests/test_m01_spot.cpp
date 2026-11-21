/** @file test_m01_spot.cpp
 * @brief Проверка фазового сдвига слабой текстуры с ярким пятном, закреплённым в кадре.
 */
#include "laser_spot.h"
#include "phase_masked.h"
#include <cassert>

/** @brief Сравнивает чистую пару с той же парой после добавления и подавления засветки.
 * @return Ноль при совпадении с заданным сдвигом с точностью в один пиксель.
 */
int main()
{
    cv::Mat floor(540, 960, CV_8U), moved;
    cv::RNG rng(42);
    rng.fill(floor, cv::RNG::UNIFORM, 95, 145);
    cv::GaussianBlur(floor, floor, {7,7}, 1.5);
    cv::Mat shift = (cv::Mat_<double>(2,3) << 1,0,10, 0,1,5);
    cv::warpAffine(floor, moved, shift, floor.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
    for (int laser = 0; laser <= 1; ++laser) {
        MaskedPhaseState state;
        MaskedPhaseResult result;
        masked_phase_init(state, 192, 0.2, 0.5, 0.2, 0);
        for (cv::Mat frame : {floor, moved}) {
            if (laser) cv::circle(frame, {490,169}, 12, cv::Scalar(255), -1);
            cv::Rect spot = m01_spot(frame);
            assert(laser ? spot.contains({490,169}) : spot.empty());
            masked_phase_update(state,frame,1000,0,0,0,0,result,0,{},spot);
        }
        assert(result.accepted && cv::norm(result.delta-cv::Point2d(10,5)) < 1);
    }
    return 0;
}
