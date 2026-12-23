/** @file grf500.h
 * @brief Дальномер LightWare GRF-500 для службы rangefinder, UART 115200 8N1.
 */
#pragma once
#include "range_service.h"

/** @brief История выбора отражения одного открытия UART. */
typedef struct {
    uint64_t ns; ///< Монотонное время последнего принятого пакета.
    int mm;      ///< Выбранная дальность, ноль до первого измерения.
} GrfEcho;

/** @brief Выбрать отражение из пяти пар int32 пакета 45 после проверки CRC.
 * @param history Состояние одного потока. @param data Первые 40 байт данных.
 * @param ns Время приёма пакета, нс. @return Миллиметры либо −1 без надёжной цели.
 */
int grf500_select(GrfEcho *history, const uint8_t *data, uint64_t ns);

/** @brief Запросить модель и принимать поток 6 до отключения или остановки.
 * @param fd Настроенный неблокирующий UART под блокировкой службы.
 * @param stopping Признак завершения. @param event Получатель событий дальномера.
 * @param raw Получатель байтов UART либо NULL. @param context Контекст обработчиков.
 */
void grf500_run(int fd, int (*stopping)(void), void (*event)(void *, const RangeEvent *),
                RangeRawWriter raw, void *context);
