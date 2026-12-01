/** @file board_timing.h
 * @brief Виртуальная очередь камеры и оценка времени трекера RV1106 для ПК-стенда.
 */
#pragma once
#include <cstddef>
#include <deque>

/** @brief Очередь одного прогона в миллисекундах модельного времени. */
struct BoardTiming {
    std::deque<double> waiting; ///< Моменты начала обработки ожидающих кадров.
    double busy_until = 0;      ///< Момент освобождения трекера.
    std::size_t processed = 0;  ///< Индекс следующего покадрового замера.

    /** @brief Освободить занятые ранее буферы и проверить место для снятого кадра.
     * @param[in] arrival Время съёмки, мс, в порядке возрастания.
     * @param[in] capacity Число буферов для ожидающих кадров, не менее одного.
     * @return true, если кадр может быть передан трекеру.
     */
    bool accepts(double arrival, std::size_t capacity);

    /** @brief Учесть принятый кадр после выбора фактического алгоритма трекером.
     * @param[in] arrival Время съёмки, мс.
     * @param[in] cost Время подготовки и обработки кадра, мс.
     * @return Задержка от съёмки до результата, мс.
     */
    double finish(double arrival, double cost);
};

/** @brief Оценить длительность обработки кадра по серии замеров RV1106.
 * @param[in] index Порядковый номер обработанного кадра, серия повторяется циклически.
 * @param[in] phase Выбран фазовый алгоритм.
 * @param[in] imu Есть углы IMU.
 * @param[in] width Ширина входного кадра в пикселях.
 * @param[in] height Высота входного кадра в пикселях.
 * @param[in] phase_width Ширина рабочей копии ФК в пикселях.
 * @return Оценка времени трекера, мс, без подготовки кадра.
 */
double board_tracker_ms(std::size_t index, bool phase, bool imu, int width, int height, int phase_width);
