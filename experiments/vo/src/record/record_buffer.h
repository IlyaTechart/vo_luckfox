/** @file record_buffer.h
 * @brief Область одной порции для vo -rec. Владельца меняет record_io под мьютексом. */
#pragma once
#include <stddef.h>
#include <stdint.h>

#define RECORD_CHANNELS 16 ///< Лимит файлов одного сеанса.
#define RECORD_CAPACITY (4u * 1024 * 1024) ///< Байты одной области с заголовками.

typedef struct {
    int fd;          ///< Открытый файл получателя.
    uint32_t first;  ///< Начало списка блоков плюс один. Ноль означает пустой список.
    uint32_t last;   ///< Последний блок плюс один.
} RecordList;

typedef struct {
    unsigned char *data; ///< Одна половина общей памяти.
    size_t used;         ///< Размер зарезервированной части.
    uint64_t oldest_ns; ///< Время первой резервации этой порции.
    unsigned copying;    ///< Сколько производителей ещё копируют данные.
    RecordList files[RECORD_CHANNELS]; ///< Порядок блоков каждого канала.
} RecordBuffer;

/** @brief Рассчитать место с заголовком и выравниванием.
 * @param len Размер данных. @return Занимаемые байты или значение больше ёмкости. */
size_t buffer_cost(size_t len);
/** @brief Добавить блок в список файла под мьютексом, после проверки ёмкости.
 * @param b Заполняемая область. @param id Номер канала. @param fd Файл.
 * @param len Размер данных. @return Адрес для копирования без блокировки. */
void *buffer_reserve(RecordBuffer *b, unsigned id, int fd, size_t len);
/** @brief Записать закрытую область в порядке регистрации файлов, видео раньше индекса.
 * @param b Готовая область. @return 0 либо код ошибки. */
int buffer_write(const RecordBuffer *b);
