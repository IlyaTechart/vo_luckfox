/** @file record_writer.h
 * @brief Внутренние операции потока vo-record-io. Применяются только при записи. */
#pragma once
#include <stdint.h>
#include <sys/uio.h>

/** @brief Прочитать монотонные часы. @return Наносекунды от старта системы. */
uint64_t writer_now(void);
/** @brief Обнулить измерения перед запуском потока. */
void writer_reset(void);
/** @brief Вывести сводку после остановки потока. */
void writer_report(void);
/** @brief Записать все фрагменты с обработкой неполных записей. Вектор расходуется.
 * @param fd Файл. @param vec Изменяемые фрагменты. @param count Число фрагментов.
 * @return 0 или код ошибки. */
int writer_send(int fd, struct iovec *vec, int count);
/** @brief Синхронизировать файловую систему.
 * @param dir Дескриптор каталога. @return 0 или код ошибки. */
int writer_sync(int dir);
