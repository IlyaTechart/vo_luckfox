/** @file imx290_ae.h
 * @brief Автовыдержка IMX290 для общего цикла vo. Вызывать только при активном захвате.
 */
#pragma once
#include <stddef.h>
#include <stdio.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief Измеряет яркость и регулирует выдержку через I2C на плате RV1106.
 * @param y Плоскость яркости до отрисовки. @param width Ширина. @param height Высота.
 * @param stride Шаг строки в байтах. @param t Монотонное время экспозиции, с.
 */
void imx290_ae_update(const unsigned char *y, int width, int height, size_t stride, double t);
/** @brief Вывести последнюю прочитанную выдержку и измеренную яркость в журнал vo. @param out Поток статистики. */
void imx290_ae_report(FILE *out);
/** @brief Закрыть шину и сбросить состояние после сеанса камеры. */
void imx290_ae_close(void);
#ifdef __cplusplus
}
#endif
