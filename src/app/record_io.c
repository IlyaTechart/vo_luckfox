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
#include <sys/syscall.h>
#include <time.h>

#define QUEUE_BYTES (8u * 1024 * 1024) ///< Лимит памяти очереди, включая блок в работе.
#define OUTPUT_COUNT 10 ///< Видео, индекс, статистика и журналы одного трекера.

typedef struct Block {
    struct Block *next; ///< Следующий блок по порядку поступления.
    size_t size;        ///< Число байт в data.
    int fd;             ///< Действителен до завершения писателя.
    char data[];        ///< Копия байтов; буфер кодера можно вернуть сразу.
} Block;

typedef struct {
    int fd;             ///< Настоящий файл; доступ к диску только у писателя.
    FILE *stream;       ///< Буфер форматированного вывода производителя.
} Output;

static Output outputs[OUTPUT_COUNT]; ///< Зарегистрированные до начала захвата файлы.
static int count, directory = -1;    ///< Число файлов и дескриптор файловой системы.
static pthread_t writer;             ///< Владелец write и syncfs.
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER; ///< Защита очереди и ошибки.
static pthread_cond_t ready;         ///< Пробуждение на поступление данных или остановку.
static Block *head, *tail;           ///< FIFO всех файлов, включая видео перед строкой индекса.
static size_t used, peak;            ///< Занятые байты и максимум за сеанс.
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

/** @brief Скопировать данные в ограниченную очередь stdio. @param cookie Выходной файл.
 * @param data Данные производителя. @param size Число байт. @return Принято байт или 0 при ошибке. */
static ssize_t enqueue(void *cookie, const char *data, size_t size)
{
    if (!size) return 0;
    pthread_mutex_lock(&lock);
    if (QUEUE_BYTES - used < sizeof(Block) || size > QUEUE_BYTES - used - sizeof(Block))
        fail(ENOBUFS);
    Block *block = NULL;
    if (!failure && !(block = malloc(sizeof(*block) + size))) fail(ENOMEM);
    if (!block) {
        int err = failure;
        pthread_mutex_unlock(&lock);
        errno = err;
        return 0;
    }
    block->fd = ((Output *)cookie)->fd;
    block->size = size;
    block->next = NULL;
    memcpy(block->data, data, size);
    if (tail) tail->next = block;
    else head = block;
    tail = block;
    used += sizeof(*block) + size;
    if (used > peak) peak = used;
    if (head == block) pthread_cond_signal(&ready);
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

/** @brief Передать весь блок ядру с учётом частичной записи. @param b Блок очереди.
 * @return 0 при успехе, иначе код errno. */
static int write_block(const Block *b)
{
    size_t pos = 0;
    while (pos < b->size) {
        ssize_t n = write(b->fd, b->data + pos, b->size - pos);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return n < 0 ? errno : EIO;
        pos += n;
    }
    return 0;
}

/** @brief Подтвердить данные каталога и файлов одной файловой системы.
 * @return 0 при успехе, иначе код errno. */
static int sync_volume(void)
{
    long rc;
    do { rc = syscall(SYS_syncfs, directory); } while (rc < 0 && errno == EINTR);
    return rc < 0 ? errno : 0;
}

/** @brief Записывать блоки по порядку и раз в секунду синхронизировать накопитель.
 * @param arg Не используется. @return NULL. */
static void *write_loop(void *arg)
{
    (void)arg;
    prctl(PR_SET_NAME, "vo-record-io");
    struct timespec deadline, now;
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec++;
    int io_error = 0;
    pthread_mutex_lock(&lock);
    for (;;) {
        int rc = 0;
        while (!head && !stopping && !rc)
            rc = pthread_cond_timedwait(&ready, &lock, &deadline);
        if (!head && stopping) break;
        Block *b = head;
        if (b) {
            head = b->next;
            if (!head) tail = NULL;
        }
        pthread_mutex_unlock(&lock);
        // При ошибке диска индекс не должен обогнать последний записанный видеопакет.
        if (b && !io_error) io_error = write_block(b);
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (now.tv_sec > deadline.tv_sec ||
            (now.tv_sec == deadline.tv_sec && now.tv_nsec >= deadline.tv_nsec)) {
            if (!io_error) io_error = sync_volume();
            clock_gettime(CLOCK_MONOTONIC, &deadline);
            deadline.tv_sec++;
        }
        pthread_mutex_lock(&lock);
        if (io_error) fail(io_error);
        if (b) {
            used -= sizeof(*b) + b->size;
            free(b);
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
    directory = open(dir, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (directory < 0) return -1;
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
    if (rc) { close(directory); directory = -1; errno = rc; return -1; }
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
    if (failure) err = failure;
    int sync_error = sync_volume();
    if (sync_error && !err) err = sync_error;
    for (int i = 0; i < count; i++)
        if (close(outputs[i].fd) < 0 && !err) err = errno;
    close(directory);
    directory = -1;
    pthread_cond_destroy(&ready);
    fprintf(stderr, "vo: record queue peak %zu/%u bytes, %s\n", peak, QUEUE_BYTES,
            err ? strerror(err) : "drained");
    count = stopping = failure = 0;
    peak = 0;
    if (err) { errno = err; return -1; }
    return 0;
}
