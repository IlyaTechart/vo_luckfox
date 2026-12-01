/** @file range_preview.h
 * @brief Отображение обмена с физическим JC02-1 в веб-интерфейсе.
 */
#pragma once
#include "range_service.h"
/** @brief Обновляет снимок для веба. @param[in] e Заимствованное событие владельца UART. */
void range_preview(const RangeEvent *e);
