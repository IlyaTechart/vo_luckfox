/** @file h265_packet.h
 * @brief Проверка точки возобновления записи потока Annex B после пропуска пакета. */
#pragma once
#include <stddef.h>
#include <stdint.h>

/** @brief Найти первую видеосекцию, пропуская заголовки параметров и SEI.
 * @param data Пакет кодера. @param size Длина пакета. @return true для кадра IDR. */
static inline bool h265_is_idr(const uint8_t *data, size_t size)
{
    for (size_t i = 2; i + 2 < size; ++i) {
        if (data[i] != 1 || data[i-1] || data[i-2]) continue;
        unsigned type = (data[i+1] >> 1) & 63;
        if (type < 32) return type == 19 || type == 20;
    }
    return false;
}
