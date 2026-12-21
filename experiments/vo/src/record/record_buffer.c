/** @file record_buffer.c
 * @brief Группировка по файлам без второй копии пакетов. Включается ключом -rec-batch-ms. */
#include "record_buffer.h"
#include "record_writer.h"

typedef struct {
    uint32_t size; ///< Число байтов без выравнивания.
    uint32_t next; ///< Следующее смещение плюс один.
} Chunk;

size_t buffer_cost(size_t len)
{
    if (len > RECORD_CAPACITY) return RECORD_CAPACITY + 1;
    return sizeof(Chunk) + (len + 7u) / 8u * 8u;
}

void *buffer_reserve(RecordBuffer *b, unsigned id, int fd, size_t len)
{
    RecordList *list = b->files + id;
    uint32_t offset = (uint32_t)b->used;
    Chunk *chunk = (Chunk *)(b->data + offset);
    *chunk = (Chunk){(uint32_t)len, 0};
    if (list->last) {
        Chunk *prev = (Chunk *)(b->data + (list->last - 1));
        prev->next = offset + 1;
    } else {
        list->first = offset + 1;
        list->fd = fd;
    }
    list->last = offset + 1;
    b->used += buffer_cost(len);
    return chunk + 1;
}

int buffer_write(const RecordBuffer *b)
{
    for (unsigned id = 0; id < RECORD_CHANNELS; ++id) {
        const RecordList *list = b->files + id;
        uint32_t pos = list->first;
        while (pos) {
            // Ограничиваем размер стека писателя независимо от числа строк CSV.
            struct iovec vec[64];
            int n = 0;
            while (pos && n < 64) {
                Chunk *chunk = (Chunk *)(b->data + (pos - 1));
                vec[n++] = (struct iovec){chunk + 1, chunk->size};
                pos = chunk->next;
            }
            int err = writer_send(list->fd, vec, n);
            if (err) return err;
        }
    }
    return 0;
}
