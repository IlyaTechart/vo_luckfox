/** @file range_packet.h
 * @brief Формат RF версии 1: 48 байт, целые числа в сетевом порядке.
 */
#pragma once
#include <stdint.h>

#define RANGE_PACKET_SIZE 48 ///< Полная длина одной датаграммы.

/** @brief Упаковывает датаграмму без зависимости от ABI ARM/ПК.
 * @param[out] out Буфер RANGE_PACKET_SIZE. @param[in] kind 1 RX, 2 STATUS, 3 TX.
 * @param[in] session Идентификатор запуска. @param[in] seq Номер события.
 * @param[in] ns Время CLOCK_MONOTONIC. @param[in] mm Дальность или отрицательный код.
 * @param[in] result ASCII-код результата до 15 символов.
 */
void range_packet_encode(uint8_t out[RANGE_PACKET_SIZE], unsigned kind, uint64_t session,
                         uint64_t seq, uint64_t ns, int mm, const char *result);

/** @brief Тело проверенной датаграммы RF v1, в порядке байтов хоста. */
typedef struct {
    unsigned kind;
    uint64_t session, seq, ns;
    int32_t mm;
    char result[16];
} RangePacket;

/** @brief Проверяет формат и читает поля RF.
 * @param[in] buf Данные. @param[in] size Размер фактически полученного сообщения.
 * @param[out] p Декодированные поля. @return 1 при успехе.
 */
int range_packet_decode(const uint8_t *buf, unsigned size, RangePacket *p);
