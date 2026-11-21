/** @file m01.h
 * @brief Фоновый приём телеметрии лазерного дальномера M01.
 */
#pragma once
#include "m01_scale.h"
#ifdef __cplusplus
extern "C" {
#endif

/** @brief Запускает один поток приёма с повторным открытием порта.
 * @param[in] device Путь к UART, действительный до m01_stop().
 * @return 0 при запуске, код pthread при ошибке. Вызывает один владелец.
 */
int m01_start(const char *device);
/** @brief Копирует ответы, полученные к моменту экспозиции, без обращения к UART или диску.
 * @param[in] frame_time Время кадра CLOCK_MONOTONIC, с.
 * @param[out] out Снимок, принадлежащий вызывающему потоку.
 */
void m01_frame_history(double frame_time, M01History *out);
/** @brief Останавливает запущенный поток и дожидается закрытия UART. */
void m01_stop(void);
#ifdef __cplusplus
}
#endif
