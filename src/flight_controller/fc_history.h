/** @file fc_history.h
 * @brief Внутренний вход истории ФК. Публичные функции чтения объявлены в fc_client.h.
 */
#pragma once
#include "fc_client.h"

/** @brief Применяет один снимок, сохраняя отдельные отсчёты углов, позиции, IMU и давления.
 * @param[in] packet Снимок владельца UART. @param[in] gap Пропуск в очереди IPC.
 */
void fc_history_accept(const FcPacket &packet,bool gap);
/** @brief Сбрасывает показания и историю измерений сразу после закрытия IPC. */
void fc_history_reset();
