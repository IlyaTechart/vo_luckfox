/** @file grf500.h
 * @brief Дальномер LightWare GRF-500 для службы rangefinder, UART 115200 8N1.
 */
#pragma once
#include "range_service.h"

/** @brief Запросить модель и принимать поток 6 до отключения или остановки.
 * @param fd Настроенный неблокирующий UART под блокировкой службы.
 * @param stopping Признак завершения. @param event Получатель событий дальномера.
 * @param raw Получатель байтов UART либо NULL. @param context Контекст обработчиков.
 */
void grf500_run(int fd, int (*stopping)(void), void (*event)(void *, const RangeEvent *),
                RangeRawWriter raw, void *context);
