/** @file m01.h
 * @brief Приём телеметрии JC02-1 через IPC.
 */
#pragma once
#include "m01_scale.h"
#ifdef __cplusplus
extern "C" {
#endif

/** @brief Открывает сокет и запускает отдельный процесс rangefinder.
 * @param[in] device Путь к UART для дочернего процесса.
 * @param[in] endpoint Имя абстрактного Unix-сокета с префиксом @.
 * @param[in] log Путь range.csv либо "-" без записи. Строки копируются.
 * @param[in] session_fd Блокировка сеанса (fd ≥ 4) до m01_stop или -1 на отдельном стенде.
 * @return 0 при запуске, -1 при ошибке. Вызывает один владелец.
 */
int m01_start(const char *device, const char *endpoint, const char *log, int session_fd);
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
