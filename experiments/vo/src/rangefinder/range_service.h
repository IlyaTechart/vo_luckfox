/** @file range_service.h
 * @brief Однопоточный приём JC02-1 или GRF-500 с повторным открытием UART.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

/** @brief Событие порта; память bytes действительна только до выхода из обработчика. */
typedef struct {
    const char *kind;       ///< TX, RX или STATUS.
    const char *result;     ///< Код декодирования или состояния порта.
    uint64_t mono_ns;       ///< Время приёма по CLOCK_MONOTONIC, нс.
    int mm;                 ///< Миллиметры, -1 без дальности, -2 для служебного события.
    const uint8_t *bytes;   ///< Бинарный пакет или NULL для STATUS.
    size_t length;          ///< Размер пакета, байты.
} RangeEvent;

/** @brief Синхронная копия байтов успешного read/write до разбора пакетов.
 * @param[in,out] ctx Контекст службы. @param[in] ns Метка CLOCK_MONOTONIC.
 * @param[in] direction RX или TX. @param[in] data Байты на время вызова.
 * @param[in] size Фактическое число прочитанных или записанных байтов.
 */
typedef void (*RangeRawWriter)(void *ctx, uint64_t ns, const char *direction,
                               const uint8_t *data, size_t size);

/** @brief Обслуживает порт до запроса остановки. Порт открывает и закрывает этот вызов.
 * @param[in] device Путь к UART или псевдотерминалу.
 * @param[in] stopping Функция проверки запроса остановки.
 * @param[in] event Синхронный обработчик в том же потоке.
 * @param[in] raw Необязательный обработчик исходных байтов UART.
 * @param[in,out] context Контекст обработчика на всё время работы.
 */
void range_run(const char *device, int (*stopping)(void),
               void (*event)(void *, const RangeEvent *), RangeRawWriter raw, void *context);
