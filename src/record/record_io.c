/** @file record_io.c
 * @brief Один писатель для сжатого видео, его индекса и журналов vo -rec.
 */
#define _GNU_SOURCE
#include "record_io.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include "record_writer.h"
#include <time.h>

#define QUEUE_BYTES (8u * 1024 * 1024) ///< Лимит памяти очереди, включая блок в работе.
#define OUTPUT_COUNT 10 ///< Видео, индекс, статистика и журналы одного трекера.

typedef struct {
    uint32_t size; ///< Размер данных в байтах. Ноль, пока производитель копирует данные.
    int fd;        ///< Дескриптор файла, открыт до остановки писателя.
} BlockHeader;
_Static_assert(QUEUE_BYTES % sizeof(BlockHeader) == 0, "ring size must fit whole headers");

typedef struct {
    int fd;             ///< Настоящий файл; доступ к диску только у писателя.
    FILE *stream;       ///< Буфер форматированного вывода производителя.
} Output;

static Output outputs[OUTPUT_COUNT]; ///< Зарегистрированные до начала захвата файлы.
static int count, directory = -1;    ///< Число файлов и дескриптор файловой системы.
static pthread_t writer;             ///< Владелец write и syncfs.
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER; ///< Защита очереди и ошибки.
static pthread_cond_t ready;         ///< Пробуждение на поступление данных или остановку.
static unsigned char *ring;          ///< Кольцо для всех файлов, выделяется один раз на сеанс.
static size_t head;                  ///< Начало старейшей записи, включая передаваемую ядру.
static size_t used, peak;            ///< Занятые байты и максимум за сеанс.
static unsigned sync_ms; ///< Период подтверждения данных в миллисекундах.
static int stopping, failure;         ///< Завершение и первая ошибка сеанса под lock.

/** @brief Сохранить первую причину ошибки. Вызывается под lock. @param err Код errno. */
static void fail(int err)
{
    if (!failure) failure = err;
}

int record_error(void)
{
    pthread_mutex_lock(&lock);
    int err = failure;
    pthread_mutex_unlock(&lock);
    return err;
}

/** @brief Найти место под заголовок и данные с округлением до границы следующего заголовка.
 * @param bytes Длина данных до QUEUE_BYTES. @return Число занятых байтов кольца. */
static size_t block_span(size_t bytes)
{
    const size_t unit = sizeof(BlockHeader);
    return unit + ((bytes + unit - 1) / unit) * unit;
}

/** @brief Найти длину непрерывного участка до конца кольца.
 * @param pos Позиция в кольце. @param bytes Оставшаяся длина. @return Длина первой части. */
static size_t contiguous(size_t pos, size_t bytes)
{
    return bytes < QUEUE_BYTES - pos ? bytes : QUEUE_BYTES - pos;
}

/** @brief Зарезервировать место, скопировать данные без мьютекса и опубликовать блок.
 * @param cookie Выходной файл.
 * @param data Данные производителя. @param size Число байт. @return Принято байт или 0 при ошибке. */
static ssize_t enqueue(void *cookie, const char *data, size_t size)
{
    if (!size) return 0;
    pthread_mutex_lock(&lock);
    if (size > QUEUE_BYTES || block_span(size) > QUEUE_BYTES - used)
        fail(ENOBUFS);
    if (failure) {
        int err = failure;
        pthread_mutex_unlock(&lock);
        errno = err;
        return 0;
    }
    size_t offset = (head + used) % QUEUE_BYTES;
    BlockHeader *block = (BlockHeader *)(ring + offset);
    block->size = 0;
    block->fd = ((Output *)cookie)->fd;
    used += block_span(size);
    if (used > peak) peak = used;
    pthread_mutex_unlock(&lock);

    size_t pos = (offset + sizeof(*block)) % QUEUE_BYTES;
    size_t first = contiguous(pos, size);
    memcpy(ring + pos, data, first);
    if (first < size) memcpy(ring, data + first, size - first);

    // Следующий производитель может закончить раньше. Писатель всегда начинает с head.
    pthread_mutex_lock(&lock);
    block->size = (uint32_t)size;
    if (offset == head) pthread_cond_signal(&ready);
    pthread_mutex_unlock(&lock);
    return size;
}

/** @brief Отметить закрытие stdio. Дескриптор нужен очереди до её опустошения.
 * @param cookie Выходной файл. @return 0. */
static int close_stream(void *cookie)
{
    ((Output *)cookie)->stream = NULL;
    return 0;
}

/** @brief Передать ядру блок из кольца с учётом перехода через конец и частичных записей.
 * @param fd Файл назначения. @param pos Начало данных. @param size Размер данных.
 * @return 0 при успехе, иначе код errno. */
static int write_block(int fd, size_t pos, size_t size)
{
    while (size) {
        size_t len = contiguous(pos, size);
        struct iovec vec = {ring + pos, len};
        int err = writer_send(fd, &vec, 1);
        if (err) return err;
        pos = (pos + len) % QUEUE_BYTES;
        size -= len;
    }
    return 0;
}

/** @brief Вычислить следующую границу синхронизации.
 * @param deadline Метка в шкале CLOCK_MONOTONIC. */
static void next_sync(struct timespec *deadline)
{
    uint64_t ns = writer_now() + (uint64_t)sync_ms * 1000000;
    deadline->tv_sec = ns / 1000000000;
    deadline->tv_nsec = ns % 1000000000;
}

/** @brief Записывать блоки по порядку и периодически синхронизировать накопитель.
 * @param arg Не используется. @return NULL. */
static void *write_loop(void *arg)
{
    (void)arg;
    prctl(PR_SET_NAME, "vo-record-io");
    struct timespec deadline, now;
    next_sync(&deadline);
    int io_error = 0;
    pthread_mutex_lock(&lock);
    for (;;) {
        int rc = 0;
        BlockHeader *block = (BlockHeader *)(ring + head);
        while (!(used && block->size) && !(stopping && !used) && !rc)
            rc = pthread_cond_timedwait(&ready, &lock, &deadline);
        if (stopping && !used) break;
        size_t size = used ? block->size : 0;
        size_t pos = (head + sizeof(*block)) % QUEUE_BYTES;
        pthread_mutex_unlock(&lock);
        // При ошибке диска индекс не должен обогнать последний записанный видеопакет.
        if (size && !io_error) io_error = write_block(block->fd, pos, size);
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (now.tv_sec > deadline.tv_sec ||
            (now.tv_sec == deadline.tv_sec && now.tv_nsec >= deadline.tv_nsec)) {
            if (!io_error) io_error = writer_sync(directory);
            next_sync(&deadline);
        }
        pthread_mutex_lock(&lock);
        if (io_error) fail(io_error);
        if (size) {
            // Только после возврата из write этот участок можно отдать производителям снова.
            size_t span = block_span(size);
            head = (head + span) % QUEUE_BYTES;
            used -= span;
        }
    }
    pthread_mutex_unlock(&lock);
    return NULL;
}

/** @brief Освободить ресурсы при раннем выходе из инициализации камеры. */
static void finish_on_exit(void)
{
    if (directory >= 0) record_finish();
}

int record_start(const char *dir)
{
    return record_start_timed(dir, 1000);
}

int record_start_timed(const char *dir, unsigned interval)
{
    if (directory >= 0) { errno = EBUSY; return -1; }
    if (!interval || interval > 60000) { errno = EINVAL; return -1; }
    sync_ms = interval;
    writer_reset();
    directory = open(dir, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (directory < 0) return -1;
    ring = malloc(QUEUE_BYTES);
    if (!ring) {
        close(directory);
        directory = -1;
        errno = ENOMEM;
        return -1;
    }
    pthread_condattr_t attr;
    int rc = pthread_condattr_init(&attr);
    if (!rc) {
        rc = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        if (!rc) rc = pthread_cond_init(&ready, &attr);
        pthread_condattr_destroy(&attr);
    }
    if (!rc) {
        rc = pthread_create(&writer, NULL, write_loop, NULL);
        if (rc) pthread_cond_destroy(&ready);
    }
    if (rc) {
        free(ring);
        ring = NULL;
        close(directory);
        directory = -1;
        errno = rc;
        return -1;
    }
    if (atexit(finish_on_exit)) { record_finish(); errno = ENOMEM; return -1; }
    return 0;
}

/** @brief Передать владение открытым дескриптором очереди.
 * @param fd Файл для записи. @param mode Режим stdio. @return Поток или NULL. */
static FILE *attach(int fd, const char *mode)
{
    if (fd < 0) return NULL;
    if (count == OUTPUT_COUNT) { close(fd); errno = EMFILE; return NULL; }
    Output *out = &outputs[count];
    out->fd = fd;
    cookie_io_functions_t ops = {.write = enqueue, .close = close_stream};
    out->stream = fopencookie(out, mode, ops);
    if (!out->stream) { int err = errno; close(fd); errno = err; return NULL; }
    count++;
    return out->stream;
}

FILE *record_open(const char *path, const char *mode)
{
    return attach(open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666), mode);
}

FILE *record_status_stream(void)
{
    struct stat st;
    if (fstat(STDOUT_FILENO, &st)) return NULL;
    if (!S_ISREG(st.st_mode)) return stdout;
    if (fflush(stdout)) return NULL;
    return attach(fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 3), "w");
}

int record_finish(void)
{
    if (directory < 0) return 0;
    int err = 0;
    // Сначала stdio передаёт остатки в очередь. Производители к этому моменту остановлены.
    for (int i = 0; i < count; i++)
        if (outputs[i].stream && fclose(outputs[i].stream) && !err) err = errno;
    pthread_mutex_lock(&lock);
    stopping = 1;
    pthread_cond_signal(&ready);
    pthread_mutex_unlock(&lock);
    pthread_join(writer, NULL);
    free(ring);
    ring = NULL;
    if (failure) err = failure;
    int sync_error = writer_sync(directory);
    if (sync_error && !err) err = sync_error;
    for (int i = 0; i < count; i++)
        if (close(outputs[i].fd) < 0 && !err) err = errno;
    close(directory);
    directory = -1;
    pthread_cond_destroy(&ready);
    fprintf(stderr, "vo: record queue peak %zu/%u bytes, %s\n", peak, QUEUE_BYTES,
            err ? strerror(err) : "drained");
    writer_report();
    count = stopping = failure = 0;
    head = used = peak = 0;
    if (err) { errno = err; return -1; }
    return 0;
}
