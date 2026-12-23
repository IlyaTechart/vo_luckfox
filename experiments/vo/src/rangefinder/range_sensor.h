/** @file range_sensor.h
 * @brief Общий выбор датчика для VO и владельца UART при запуске.
 */
#pragma once
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/** @brief Выбрать GRF-500 через окружение стенда или файл на плате.
 * @param device Путь UART. @return 1 для GRF-500, 0 для JC02-1.
 */
static inline int range_uses_grf500(const char *device)
{
    const char *sensor = getenv("VO_RANGE_SENSOR");
    if (sensor) return !strcmp(sensor,"grf500");
    return !strcmp(device,"/dev/ttyS3") && access("/userdata/grf500.enable",F_OK) == 0;
}
