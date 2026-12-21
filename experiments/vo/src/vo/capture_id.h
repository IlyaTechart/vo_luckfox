/** @file capture_id.h
 * @brief Идентификаторы текущего и предыдущего обработанных кадров камеры в журналах корреляции.
 */
#pragma once

inline int trace_capture_id = -1; ///< Номер текущей экспозиции в frames.csv.
inline int trace_previous_id = -1; ///< Предыдущая обработанная экспозиция может отстоять на несколько кадров.

/** @brief Сохранить идентификатор перед расчётом трекера. @param frame Номер экспозиции. */
inline void trace_set_capture(int frame)
{
    trace_previous_id = trace_capture_id;
    trace_capture_id = frame;
}
