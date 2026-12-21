/** @file flight_mux.h
 * @brief Временная шкала камеры для MP4 на ПК, время в микросекундах.
 */
#pragma once
#include <cstdint>
#include <string>
#include <vector>

/** @brief Перенести пакеты видео без B-кадров в MP4 по меткам экспозиции.
 * @param input Исходный поток H.264/H.265 либо MP4. @param output Итоговый MP4.
 * @param times Время каждого доступного кадра в порядке показа.
 * @return true после успешной записи всех перечисленных кадров и замены файла.
 */
bool flight_mux(const std::string &input, const std::string &output, const std::vector<int64_t> &times);
