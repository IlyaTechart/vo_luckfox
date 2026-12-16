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
/** @brief Создать flight.bin сразу после запуска очереди до открытия каналов. @return 0 при успехе. */
int record_binary_start(void);
/** @brief Начать запись с заданным периодом подтверждения.
 * @param dir Каталог. @param interval Период от 1 до 60000 мс. @return 0 или -1 с errno. */
int record_start_timed(const char *dir, unsigned interval);
/** @brief Начать сеанс в кольцевом или пакетном режиме.
 * @param dir Каталог. @param batch Интервал порций в мс, 0 для кольца.
 * @param interval Период syncfs в мс. @return 0 или -1 с errno. */
int record_start_mode(const char *dir, unsigned batch, unsigned interval);
/** @brief Связать пакет с индексом до первого кадра.
 * @param video Видеопоток. @param index Поток индекса. @return 0 или -1 при ошибке. */
int record_bind_video(FILE *video, FILE *index);
#define RECORD_VIDEO_DROPPED 2 ///< Пакет и индекс не приняты, нужен новый опорный кадр.
/** @brief Скопировать кадр и индекс до возврата памяти аппаратному кодеру.
 * @param src Пакет. @param size Размер. @param row Запись индекса в текущем формате. @param len Длина.
 * @return 1 при успехе, RECORD_VIDEO_DROPPED при перегрузке, 0 для stdio, -1 при ошибке. */
int record_video(const void *src, size_t size, const char *row, size_t len);
/** @brief Открыть поток вывода. @param path Новый файл. @param mode Режим w или wb. @return Поток или NULL. */
FILE *record_open(const char *path, const char *mode);
/** @brief Перенаправить секундную статистику в очередь, если stdout — файл.
 * @return Поток статистики или NULL при ошибке. */
FILE *record_status_stream(void);
/** @brief Проверить состояние очереди. @return Первая ошибка записи (errno) или 0. */
int record_error(void);
/** @brief Сообщить об ошибке доставки из потока-посредника. @param err Код errno. */
void record_fail(int err);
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
