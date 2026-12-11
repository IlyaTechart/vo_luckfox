/** @file inertial_core.h
 * @brief Бортовой адаптер ядра Bitcraze. Один экземпляр на процесс vo_phase, вызовы из потока VO.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief Начать участок с наблюдаемой скорости и ориентации.
 * @param ms Время ФК. @param angles Крен, тангаж, курс в локальных осях FLU.
 * @param vx Скорость по X трека. @param vy Скорость по Y. @param h Высота в метрах.
 */
void inertial_seed(uint32_t ms,const float angles[3],float vx,float vy,float h);
/** @brief Распространить состояние до следующей метки. @param ms Время ФК.
 * @param acc Удельная сила FRD, м/с². @param gyro Угловая скорость FRD, рад/с.
 */
void inertial_predict(uint32_t ms,const float acc[3],const float gyro[3]);
/** @brief Принять измерения на экспозиции. @param angles Ориентация FLU или NULL при повторе.
 * @param h Вертикальная высота, м. @param vx Скорость по X. @param vy Скорость по Y.
 * @param sigma Ошибка скорости, м/с, ноль при отсутствии оптики. @param xy Положение после коррекции.
 * @return Признак конечного состояния.
 */
bool inertial_correct(const float angles[3],float h,float vx,float vy,float sigma,float xy[2]);
#ifdef __cplusplus
}
#endif
