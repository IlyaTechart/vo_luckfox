/** @file board_timing.cpp
 * @brief Модель времени Luckfox по покадровым замерам. Часы ПК на прогноз не влияют.
 */
#include "board_timing.h"
#include <algorithm>
#include <iterator>

namespace {
/** @brief Мс на кадр. Первые четыре столбца из masked_phase_board_20261116,
 * кадры 0–450, вход 960×540. Последний из полёта 037, frames.csv, кадры 23–473.
 */
struct Sample {
    double klt, phase64, phase128, no_imu64, full_phase64;
};
constexpr Sample samples[] = {
#include "rv1106_timing_samples.inc"
};
}

bool BoardTiming::accepts(double arrival, std::size_t capacity)
{
    while (!waiting.empty() && waiting.front() <= arrival)
        waiting.pop_front();
    return waiting.size() < capacity;
}

double BoardTiming::finish(double arrival, double cost)
{
    double start = std::max(arrival, busy_until);
    if (start > arrival) waiting.push_back(start);
    busy_until = start + cost;
    ++processed;
    return busy_until - arrival;
}

double board_tracker_ms(std::size_t index, bool phase, bool imu, int width, int height, int phase_width)
{
    const Sample &s = samples[index % std::size(samples)];
    const double pixels = double(width) * height / (960 * 540);
    if (!phase) {
        // Форма серии RVE с исходным средним 20,569 мс. Средние стенда town
        // для 960×540 и 1920×1080 — 9,9 и 24,4 мс (docs/journal.md, 09.11).
        const double mean = 9.9 + (pixels - 1) * (24.4 - 9.9) / 3;
        return s.klt * mean / 20.569;
    }
    const double area = double(phase_width) * phase_width / (64 * 64)
                      * (double(height) / width) / (540.0 / 960);
    // Между двумя замерами интерполируем по площади рабочей копии.
    // За пределами измеренного диапазона масштабируем ближайший замер.
    double phase_ms;
    if (area <= 1) phase_ms = s.phase64 * area;
    else if (area >= 4) phase_ms = s.phase128 * area / 4;
    else phase_ms = s.phase64 + (s.phase128 - s.phase64) * (area - 1) / 3;
    if (!imu) phase_ms *= s.no_imu64 / s.phase64;
    // На полном кадре учитываем наблюдавшуюся разницу с полётным профилем.
    const double full_weight = std::clamp((pixels - 1) / 3, 0.0, 1.0);
    return std::max(0.0, phase_ms + full_weight * (s.full_phase64 - s.phase64));
}
