/** @file jc02_protocol.h
 * @brief Формат измерений дальномера JC02-1.
 */
#pragma once
#include <stddef.h>
#include <stdint.h>

/** @brief Ищет кадр в начале буфера.
 * @param[in] b Принятые байты. @param[in] n Число байтов.
 * @param[out] mm Дальность, -1 без отражения, -2 если измерения нет.
 * @param[out] result Код события диагностики или NULL для неполного пакета и шума.
 * @param[out] length Полная длина распознанного пакета, включая ошибочный.
 * @return Число обработанных байтов или 0 при неполном кадре.
 */
size_t jc02_parse(const uint8_t *b, size_t n, int *mm, const char **result, size_t *length);
