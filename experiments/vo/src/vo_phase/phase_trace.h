/** @file phase_trace.h
 * @brief Журнал BLPOC в каталоге vo -rec. Один писатель в потоке камеры.
 */
#pragma once
#include "phase_masked.h"

/** @brief Создать phase_attempts.csv. @param dir Каталог записи. @return Успех. */
bool phase_trace_open(const char *dir);
/** @brief Задать номер из frames.csv и начать группу попыток. @param frame Номер кадра. */
void phase_trace_frame(int frame);
/** @brief Снять контраст уже измеренной пары. @param a Опора. @param b Текущий ROI. */
void phase_trace_contrast(double a, double b);
/** @brief Найти второй пик с учётом периодичности FFT, только во время записи.
 * @param map Поверхность BLPOC. @param peak Координаты первого пика.
 */
void phase_trace_peaks(const cv::Mat &map, cv::Point peak);
/** @brief Сохранить строку до окончательного решения трекера.
 * @param type Вид сравнения. @param ref_id Номер экспозиции опоры. @param dt Интервал в секундах.
 * @param hint Применённый прогноз текстуры. @param r Результат пары. @param state Пороги.
 */
void phase_trace_attempt(const char *type, int ref_id, double dt, cv::Point2d hint,
                         const MaskedPhaseResult &r, const MaskedPhaseState &state);
/** @brief Опубликовать попытки с общим итогом.
 * @param decision Причина итогового решения. @param selected Использованный тип пары либо пустая строка.
 * @param error Расстояние до прогноза, px. @param disagreement Расстояние между позициями опор, px.
 */
void phase_trace_finish(const char *decision, const char *selected, double error, double disagreement);
/** @brief Синхронизировать журнал с накопителем. @return Успех. */
bool phase_trace_flush();
/** @brief Завершить запись и проверить ошибки. @return Успех. */
bool phase_trace_close();
