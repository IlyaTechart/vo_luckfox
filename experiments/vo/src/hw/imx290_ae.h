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
/** @brief Копия показаний для передачи с кадром в поток статистики. */
typedef struct {
    double ms; ///< Длительность экспозиции, мс.
    int lines; ///< Строки экспозиции или 0 при ошибке.
    int brightness; ///< Средняя яркость.
} ExposureStatus;
/** @brief Вызывать в потоке регулировки. @return Согласованные данные последнего измерения. */
ExposureStatus imx290_ae_snapshot(void);
/** @brief Вывести показания. @param out Поток статистики. @param sample Копия измерения. */
void imx290_ae_report(FILE *out, ExposureStatus sample);
/** @brief Закрыть шину и сбросить состояние после сеанса камеры. */
void imx290_ae_close(void);
#ifdef __cplusplus
}
#endif
