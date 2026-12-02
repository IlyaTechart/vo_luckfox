/** @file range_reset.h
 * @brief Локальная команда RESET процессу, владеющему UART3. Клиент запускается как rangefinder --reset.
 */
#pragma once
/** @brief Открыть управляющий сокет владельца порта. @param device Путь tty. @return Дескриптор или -1. */
int range_reset_listen(const char *device);
/** @brief Запросить RESET и дождаться результата. @param device Путь tty.
 * @return 0 при подтверждении, 2 при отсутствии службы, 1 при ошибке или тайм-ауте.
 */
int range_reset_request(const char *device);
