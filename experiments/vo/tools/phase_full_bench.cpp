/** @file phase_full_bench.cpp
 * @brief Замер фазового сравнения соседних кадров 1920×1080 на плате.
 * Вход stdin — последовательные плоскости Y по 1920×1080 байт без заголовков.
 */
#include "phase_masked.h"
#include <cstdio>
#include <utility>

/** @brief Измерить только вызов сравнения по монотонным часам OpenCV.
 * @return 0 при наличии хотя бы одной полной пары, 1 при ошибке потока.
 */
int main()
{
    cv::Mat previous(1080, 1920, CV_8UC1), current(previous.size(), CV_8UC1);
    if (std::fread(previous.data, 1, previous.total(), stdin) != previous.total()) {
        std::fprintf(stderr, "Missing first complete frame\n");
        return 1;
    }
    std::puts("pair,elapsed_ms,dx_px,dy_px,response,has_peak");
    for (int pair = 1; ; ++pair) {
        const size_t bytes = std::fread(current.data, 1, current.total(), stdin);
        if (bytes == 0 && std::feof(stdin) && !std::ferror(stdin) && pair > 1) return 0;
        if (bytes != current.total()) {
            std::fprintf(stderr, "Missing or truncated frame %d\n", pair);
            return 1;
        }
        cv::Point2d shift;
        double response;
        const int64 start = cv::getTickCount();
        const bool measured = phase_compare_full_frame(previous, current, shift, response);
        const double ms = (cv::getTickCount() - start) * 1000.0 / cv::getTickFrequency();
        std::printf("%d,%.3f,%.3f,%.3f,%.6f,%d\n", pair, ms, shift.x, shift.y, response, int(measured));
        std::fflush(stdout);
        std::swap(previous, current);
    }
}
