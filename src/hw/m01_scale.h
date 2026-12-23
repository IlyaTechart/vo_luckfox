/** @file m01_scale.h
 * @brief Привязка дальности M01 к экспозициям камеры по CLOCK_MONOTONIC.
 */
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define M01_HISTORY_SIZE 32 ///< Запас отсчётов при штатной частоте около 2 Гц.
#define M01_MAX_GAP_S 1.5   ///< Максимальный интервал между подтверждающими ответами.

typedef struct {
    double t;    ///< Время приёма ответа, CLOCK_MONOTONIC, с.
    int mm;      ///< Дальность вдоль оси камеры, мм, или -1 при потере отражения.
    uint64_t session, seq; ///< Ссылка на событие в range.csv.
} M01Reading;

typedef struct {
    M01Reading samples[M01_HISTORY_SIZE]; ///< Ответы от старого к новому.
    size_t count;                        ///< Число заполненных элементов.
} M01History;

/** @brief Средняя сглаженная дальность за интервал движения с линейной интерполяцией.
 * @param[in] h Снимок истории до момента обрабатываемого кадра.
 * @param[in] begin Начало интервала, с. @param[in] end Конец интервала, с.
 * @return Метры или NaN при неполном покрытии, скачке либо пропуске.
 */
double m01_interval_scale(const M01History *h, double begin, double end);
/** @brief Интерполировать дальность на границе шага по той же паре, что задаёт масштаб.
 * @param h Подтверждённая история. @param t Время экспозиции, с.
 * @return Дальность в метрах либо NaN без согласованной пары. */
double m01_exposure_scale(const M01History *h, double t);
/** @brief Последняя сглаженная дальность для выбора режима трекера до прихода следующего ответа.
 * @param[in] h История до времени кадра. @param[in] t Время кадра, с.
 * @return Метры или NaN, если нет пары согласованных свежих ответов.
 */
double m01_recent_scale(const M01History *h, double t);

#ifdef __cplusplus
}
#endif
