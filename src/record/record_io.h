/** @file record_io.h
 * @brief Вывод бортового сеанса через ограниченную очередь в ОЗУ. Используется при vo -rec.
 */
#pragma once
#include <stdio.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif
#ifdef VO_RECORD_IO
/** @brief Запустить писателя. @param dir Каталог записи. @return 0 при успехе. */
int record_start(const char *dir);
/** @brief Начать запись с заданным периодом подтверждения.
 * @param dir Каталог. @param interval Период от 1 до 60000 мс. @return 0 или -1 с errno. */
int record_start_timed(const char *dir, unsigned interval);
/** @brief Открыть поток вывода. @param path Новый файл. @param mode Режим w или wb. @return Поток или NULL. */
FILE *record_open(const char *path, const char *mode);
/** @brief Перенаправить секундную статистику в очередь, если stdout — файл.
 * @return Поток статистики или NULL при ошибке. */
FILE *record_status_stream(void);
/** @brief Проверить состояние очереди. @return Первая ошибка записи (errno) или 0. */
int record_error(void);
/** @brief После остановки производителей дописать очередь, подтвердить запись и закрыть файлы.
 * @return 0 при успехе, -1 с errno при ошибке. */
int record_finish(void);
#else
#define record_open fopen  ///< Инструменты ПК пишут обычные файлы.
#endif

/** @brief Передать накопленные stdio данные писателю; на ПК сохранить прежний сброс на диск.
 * @param file Поток журнала. @return 0 при успехе. */
static inline int record_flush(FILE *file)
{
    if (fflush(file) || ferror(file)) return -1;
#ifdef VO_RECORD_IO
    return 0;
#else
    return fsync(fileno(file));
#endif
}
#ifdef __cplusplus
}
#endif
