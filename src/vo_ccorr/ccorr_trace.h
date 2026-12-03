/** @file ccorr_trace.h
 * @brief Журнал попыток ZNCC при записи vo -rec, вызывается из потока обработки кадра. */
#pragma once
struct MaskedPhaseResult;

/** @brief Открыть ccorr.csv. @param directory Папка записи. @return true при успехе. */
bool ccorr_trace_open(const char *directory);
/** @brief Установить номер текущего кадра. @param frame Индекс в frames.csv. */
void ccorr_trace_frame(int frame);
/** @brief Записать результат попытки, включая отказы до поиска.
 * @param r Результат с окончательным сдвигом текстуры.
 * @param ref_id Номер экспозиции опоры. @param dt Интервал между кадрами, с.
 * @param retry Повторная попытка. @param min_overlap Порог перекрытия. @param min_crop Порог площади. */
void ccorr_trace_attempt(const MaskedPhaseResult &r, int ref_id, double dt, bool retry,
                         double min_overlap, double min_crop);
/** @brief Сбросить журнал на диск вместе с другими покадровыми данными. */
void ccorr_trace_flush();
/** @brief Закрыть журнал при остановке записи. */
void ccorr_trace_close();
