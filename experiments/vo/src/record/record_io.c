/** @file record_io.c
 * @brief Один писатель для сжатого видео, его индекса и журналов vo -rec.
 */
#define _GNU_SOURCE
#include "record_io.h"
#include "flight_codec.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include "record_writer.h"
#include "record_buffer.h"
#include <time.h>

#define QUEUE_BYTES (8u * 1024 * 1024) ///< Лимит памяти очереди, включая блок в работе.
#define LOG_RESERVE (256u * 1024u) ///< Запас для журналов, когда видео заполнило очередь.
#define OUTPUT_COUNT RECORD_CHANNELS ///< Видео, индекс, статистика и журналы одного трекера.

typedef struct {
    uint32_t size; ///< Размер данных в байтах. Ноль, пока производитель копирует данные.
    int fd;        ///< Дескриптор файла, открыт до остановки писателя.
} BlockHeader;
_Static_assert(QUEUE_BYTES % sizeof(BlockHeader) == 0, "ring size must fit whole headers");

typedef struct {
    int fd;             ///< Настоящий файл; доступ к диску только у писателя.
    unsigned channel; ///< Ноль для обычного файла, иначе канал flight.bin.
    FILE *stream;       ///< Буфер форматированного вывода производителя.
} Output;

static pthread_mutex_t registry = PTHREAD_MUTEX_INITIALIZER; ///< Регистрация файлов, без операций записи.
static Output outputs[OUTPUT_COUNT]; ///< Зарегистрированные до начала захвата файлы.
static int count, directory = -1;    ///< Число файлов и дескриптор файловой системы.
static pthread_t writer;             ///< Владелец write и syncfs.
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER; ///< Защита очереди и ошибки.
static pthread_cond_t ready;         ///< Пробуждение на поступление данных или остановку.
static unsigned char *ring;          ///< Кольцо для всех файлов, выделяется один раз на сеанс.
static size_t head;                  ///< Начало старейшей записи, включая передаваемую ядру.
static size_t used, peak;            ///< Занятые байты и максимум за сеанс.
static unsigned sync_ms; ///< Период подтверждения данных в миллисекундах.
static int bundle = -1; ///< Общий файл, дубликаты дескриптора используют одну позицию записи.
static uint32_t crc_table[256]; ///< CRC-32 IEEE для совместимости с zlib на ПК.
static const char *const channels[] = {
    "", "frames.csv", "track.csv", "phase_attempts.csv", "ccorr.csv", "video_index.csv",
    "mav.csv", "gps_track.csv", "imu.csv", "range.csv", "range_uart.log", "points.bin", "status.log"
}; ///< Постоянные номера каналов первой версии.
static int stopping, failure;         ///< Завершение и первая ошибка сеанса под lock.

/** @brief Сохранить первую причину ошибки. Вызывается под lock. @param err Код errno. */
static void fail(int err)
{
    if (!failure) failure = err;
}

void record_fail(int err)
{
    pthread_mutex_lock(&lock);
    fail(err);
    pthread_mutex_unlock(&lock);
}

int record_error(void)
{
    pthread_mutex_lock(&lock);
    int err = failure;
    pthread_mutex_unlock(&lock);
    return err;
}

static RecordBuffer banks[2]; ///< Две половины вместо кольца, суммарно 8 МиБ.
static RecordBuffer *active, *pending; ///< Заполняемая и закрытая области под lock.
static unsigned batch_ms; ///< Ноль оставляет прежний кольцевой режим.
static unsigned batches; ///< Число закрытых порций за сеанс.
static size_t bank_peak; ///< Наибольшее заполнение одной области.
static uint64_t unconfirmed_ns; ///< Самая ранняя резервация среди записанных после syncfs порций.
static uint64_t max_age_ns; ///< Наибольший возраст порции к концу успешного syncfs.
static Output *movie, *mapping; ///< Пара файлов, зарегистрированная до запуска кодера.

/** @brief Закрыть порцию. После смены новые данные всегда идут в другую половину.
 * Вызывается под lock при свободной второй области. */
static void rotate(void)
{
    pending = active;
    active = active == banks ? banks + 1 : banks;
    ++batches;
    pthread_cond_signal(&ready);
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

/** @brief Скопировать полезную часть зарезервированного блока через границу кольца.
 * @param offset Смещение заголовка. @param data Исходные байты. @param size Их количество. */
static void ring_copy(size_t offset, const void *data, size_t size)
{
    size_t pos = (offset + sizeof(BlockHeader)) % QUEUE_BYTES;
    size_t first = contiguous(pos, size);
    memcpy(ring + pos, data, first);
    if (first < size) memcpy(ring, (const unsigned char *)data + first, size - first);
}

/** @brief Зарезервировать один блок журнала или сразу видео с индексом.
 * @param a Получатель. @param src Данные. @param size Длина данных.
 * @param b Индекс либо NULL. @param row Строка индекса. @param len Длина строки.
 * @return 0, RECORD_VIDEO_DROPPED или -1 с errno. */
static int ring_submit(Output *a, const void *src, size_t size, Output *b, const void *row, size_t len)
{
    const size_t need = size > QUEUE_BYTES || len > QUEUE_BYTES ? QUEUE_BYTES + 1 :
                        block_span(size) + (b ? block_span(len) : 0);
    pthread_mutex_lock(&lock);
    if (!failure && b && need + LOG_RESERVE > QUEUE_BYTES - used) {
        pthread_mutex_unlock(&lock);
        return RECORD_VIDEO_DROPPED;
    }
    if (need > QUEUE_BYTES - used) fail(ENOBUFS);
    if (failure) {
        int err = failure;
        pthread_mutex_unlock(&lock);
        errno = err;
        return -1;
    }
    size_t offset = (head + used) % QUEUE_BYTES;
    size_t second = (offset + block_span(size)) % QUEUE_BYTES;
    BlockHeader *block = (BlockHeader *)(ring + offset);
    block->size = 0;
    block->fd = a->fd;
    used += need;
    if (used > peak) peak = used;
    pthread_mutex_unlock(&lock);

    ring_copy(offset, src, size);
    if (b) {
        // Второй блок недоступен писателю, пока не опубликован первый.
        BlockHeader *index = (BlockHeader *)(ring + second);
        index->fd = b->fd;
        index->size = (uint32_t)len;
        ring_copy(second, row, len);
    }
    pthread_mutex_lock(&lock);
    block->size = (uint32_t)size;
    if (offset == head) pthread_cond_signal(&ready);
    pthread_mutex_unlock(&lock);
    return 0;
}

/** @brief Атомарно принять один блок или пакет вместе с индексом.
 * @param a Файл. @param src Данные. @param size Длина данных.
 * @param b Файл индекса либо NULL. @param row Строка индекса. @param len Длина строки.
 * @return 0, RECORD_VIDEO_DROPPED или -1 с errno. */
static int submit(Output *a, const void *src, size_t size, Output *b, const void *row, size_t len)
{
    if (!batch_ms) return ring_submit(a, src, size, b, row, len);
    size_t need = buffer_cost(size) + (b ? buffer_cost(len) : 0);
    pthread_mutex_lock(&lock);
    // Оставляем место для телеметрии, пока писатель ждёт eMMC. Видео и индекс неделимы.
    const size_t limit = RECORD_CAPACITY - (b ? LOG_RESERVE : 0);
    if (!failure && need <= limit && active->used + need > limit && !pending)
        rotate();
    if (!failure && b && active->used + need > limit) {
        pthread_mutex_unlock(&lock);
        return RECORD_VIDEO_DROPPED;
    }
    if (need > RECORD_CAPACITY - active->used) fail(ENOBUFS);
    if (failure) {
        int err = failure;
        pthread_mutex_unlock(&lock);
        errno = err;
        return -1;
    }
    RecordBuffer *bank = active;
    if (!bank->used) bank->oldest_ns = writer_now();
    ++bank->copying;
    void *packet = buffer_reserve(bank, a - outputs, a->fd, size);
    void *index = b ? buffer_reserve(bank, b - outputs, b->fd, len) : NULL;
    used += need;
    if (used > peak) peak = used;
    if (bank->used > bank_peak) bank_peak = bank->used;
    if (!pending && bank->used >= RECORD_CAPACITY * 3 / 4) rotate();
    pthread_mutex_unlock(&lock);

    memcpy(packet, src, size);
    if (index) memcpy(index, row, len);

    pthread_mutex_lock(&lock);
    if (!--bank->copying && bank == pending) pthread_cond_signal(&ready);
    pthread_mutex_unlock(&lock);
    return 0;
}

/** @brief Оформить блок с контрольной суммой заголовка и данных.
 * @param dst Приёмник минимум на len+8 байт. @param id Канал. @param src Данные.
 * @param len Число байт. @return Размер готового блока. */
static size_t frame_block(unsigned char *dst, unsigned id, const void *src, size_t len)
{
    if (len > 4096) { record_fail(EOVERFLOW); errno = EOVERFLOW; return 0; }
    dst[0] = 0xa5;
    dst[1] = id;
    dst[2] = len & 255;
    dst[3] = len >> 8;
    if (len) memcpy(dst+4, src, len);
    uint32_t crc = UINT32_MAX;
    for (size_t i=0; i<len+4; ++i)
        crc = crc_table[(crc ^ dst[i]) & 255] ^ (crc >> 8);
    crc = ~crc;
    memcpy(dst+4+len, &crc, 4);
    return len+8;
}

int record_binary_start(void)
{
    if (directory < 0 || count || bundle >= 0) { errno = EINVAL; return -1; }
    for (unsigned i=0; i<256; ++i) {
        uint32_t c = i;
        for (unsigned k=0; k<8; ++k) c = (c >> 1) ^ (c & 1 ? 0xedb88320u : 0);
        crc_table[i] = c;
    }
    bundle = openat(directory, "flight.bin", O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC, 0666);
    if (bundle < 0) return -1;
    // Описание типов лежит в файле. При обновлении прошивки старое описание остаётся доступным.
#define FIELD_TEXT(key, text) text "\0" ///< Шаблоны разделены нулями.
    static const char formats[] = FLIGHT_FORMATS(FIELD_TEXT);
#undef FIELD_TEXT
    _Static_assert(sizeof(formats) < 4096 && FL_COUNT < 254, "flight schema too large");
    unsigned char header[sizeof(formats)+16] = "VOFLBIN\1";
    size_t n = frame_block(header+8, 0, formats, sizeof(formats)-1);
    if (!n) return -1;
    struct iovec block = {header,n+8};
    int err = writer_send(bundle,&block,1);
    if (err) { record_fail(err); errno = err; return -1; }
    flight_mode(1);
    return 0;
}

int record_bind_video(FILE *video, FILE *index)
{
    if (!ring) return 0;
    pthread_mutex_lock(&registry);
    movie = mapping = NULL;
    for (int i = 0; i < count; ++i) {
        if (outputs[i].stream == video) movie = outputs + i;
        if (outputs[i].stream == index) mapping = outputs + i;
    }
    pthread_mutex_unlock(&registry);
    if (!video || !index || !movie || !mapping || movie >= mapping) {
        movie = mapping = NULL;
        errno = EINVAL;
        return -1;
    }
    // Заголовок индекса должен опередить первую строку даже при остановке сразу после старта.
    return fflush(index);
}

int record_video(const void *src, size_t size, const char *row, size_t len)
{
    if (!ring) return 0;
    if (!movie || !mapping || !size || !len) { errno = EINVAL; return -1; }
    unsigned char block[256];
    if (mapping->channel) {
        if (len > sizeof(block)-8) { record_fail(EOVERFLOW); return -1; }
        len = frame_block(block, mapping->channel, row, len);
        if (!len) return -1;
        row = (const char *)block;
    }
    int result = submit(movie, src, size, mapping, row, len);
    return result ? result : 1;
}

/** @brief Подтвердить записанные порции и измерить их возраст без учёта буферов stdio.
 * @return 0 или код ошибки. */
static int confirm_batches(void)
{
    int err = writer_sync(directory);
    if (!err && unconfirmed_ns) {
        uint64_t age = writer_now() - unconfirmed_ns;
        if (age > max_age_ns) max_age_ns = age;
        unconfirmed_ns = 0;
    }
    return err;
}

/** @brief Выгружать порции и подтверждать файлы по независимым таймерам.
 * @param arg Не используется. @return NULL после опустошения обеих областей. */
static void *batch_loop(void *arg)
{
    (void)arg;
    prctl(PR_SET_NAME, "vo-record-io");
    uint64_t now = writer_now();
    const uint64_t period = (uint64_t)batch_ms * 1000000;
    const uint64_t confirm = (uint64_t)sync_ms * 1000000;
    uint64_t next = now + period, sync = now + confirm;
    int err = 0;
    pthread_mutex_lock(&lock);
    for (;;) {
        now = writer_now();
        if (!pending && active->used && (stopping || now >= next || now >= sync ||
                                       active->used >= RECORD_CAPACITY * 3 / 4)) rotate();
        if (pending) {
            RecordBuffer *bank = pending;
            while (bank->copying) pthread_cond_wait(&ready, &lock);
            next = writer_now() + period;
            pthread_mutex_unlock(&lock);
            if (!unconfirmed_ns) unconfirmed_ns = bank->oldest_ns;
            if (!err) err = buffer_write(bank);
            pthread_mutex_lock(&lock);
            if (err) fail(err);
            used -= bank->used;
            *bank = (RecordBuffer){.data = bank->data};
            pending = NULL;
            // После истечения срока подтвердить эту порцию даже под непрерывной нагрузкой.
            if (now < sync) continue;
        }
        if (stopping && !active->used) break;
        if (now >= sync) {
            pthread_mutex_unlock(&lock);
            if (!err) err = confirm_batches();
            sync = writer_now() + confirm;
            pthread_mutex_lock(&lock);
            if (err) fail(err);
            continue;
        }
        if (now >= next) next = now + period;
        uint64_t wake = next < sync ? next : sync;
        struct timespec deadline = {wake / 1000000000, wake % 1000000000};
        pthread_cond_timedwait(&ready, &lock, &deadline);
    }
    pthread_mutex_unlock(&lock);
    return NULL;
}

/** @brief Зарезервировать место и опубликовать блок журнала.
 * @param cookie Выходной файл.
 * @param data Данные производителя. @param size Число байт. @return Принято байт или 0 при ошибке. */
static ssize_t enqueue(void *cookie, const char *data, size_t size)
{
    if (!size) return 0;
    return submit(cookie, data, size, NULL, NULL, 0) ? 0 : (ssize_t)size;
}

/** @brief Разделить длинный вывод stdio на блоки одного канала.
 * @param cookie Получатель. @param data Байты. @param size Длина. @return Принятые байты. */
static ssize_t multiplex(void *cookie, const char *data, size_t size)
{
    unsigned char block[4096+8];
    Output *out = cookie;
    size_t done = 0;
    while (done < size) {
        size_t n = size - done < 4096 ? size - done : 4096;
        size_t len = frame_block(block, out->channel, data+done, n);
        if (!len || enqueue(cookie, (const char *)block, len) != (ssize_t)len) break;
        done += n;
    }
    return done;
}

/** @brief Отметить закрытие stdio. Дескриптор нужен очереди до её опустошения.
 * @param cookie Выходной файл. @return 0. */
static int close_stream(void *cookie)
{
    pthread_mutex_lock(&registry);
    ((Output *)cookie)->stream = NULL;
    pthread_mutex_unlock(&registry);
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
    return record_start_mode(dir, 0, interval);
}

int record_start_mode(const char *dir, unsigned batch, unsigned interval)
{
    if (directory >= 0) { errno = EBUSY; return -1; }
    if (!interval || interval > 60000 || batch > 60000) { errno = EINVAL; return -1; }
    sync_ms = interval;
    batch_ms = batch;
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
    _Static_assert(2 * RECORD_CAPACITY == QUEUE_BYTES, "buffer budget");
    banks[0] = (RecordBuffer){.data = ring};
    banks[1] = (RecordBuffer){.data = ring + RECORD_CAPACITY};
    active = banks;
    pending = NULL;
    batches = bank_peak = 0;
    unconfirmed_ns = max_age_ns = 0;
    pthread_condattr_t attr;
    int rc = pthread_condattr_init(&attr);
    if (!rc) {
        rc = pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        if (!rc) rc = pthread_cond_init(&ready, &attr);
        pthread_condattr_destroy(&attr);
    }
    if (!rc) {
        rc = pthread_create(&writer, NULL, batch_ms ? batch_loop : write_loop, NULL);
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
    static int registered; ///< Сеансы запускаются последовательно в одном процессе.
    if (!registered && atexit(finish_on_exit)) { record_finish(); errno = ENOMEM; return -1; }
    registered = 1;
    return 0;
}

/** @brief Передать владение открытым дескриптором очереди.
 * @param channel Номер канала. @param fd Файл для записи. @param mode Режим stdio. @return Поток или NULL. */
static FILE *attach_locked(int fd, const char *mode, unsigned channel)
{
    if (fd < 0) return NULL;
    if (count == OUTPUT_COUNT) { close(fd); errno = EMFILE; return NULL; }
    Output *out = &outputs[count];
    out->fd = fd;
    out->channel = channel;
    cookie_io_functions_t ops = {.write = channel ? multiplex : enqueue, .close = close_stream};
    out->stream = fopencookie(out, mode, ops);
    if (!out->stream) { int err = errno; close(fd); errno = err; return NULL; }
    count++;
    return out->stream;
}

/** @brief Зарегистрировать канал без гонки с открытием журнала поставщика.
 * @param fd Дескриптор. @param mode Режим. @param channel Номер канала. @return Поток или NULL. */
static FILE *attach(int fd, const char *mode, unsigned channel)
{
    pthread_mutex_lock(&registry);
    FILE *stream = attach_locked(fd, mode, channel);
    pthread_mutex_unlock(&registry);
    return stream;
}

FILE *record_open(const char *path, const char *mode)
{
    const char *name = strrchr(path, '/');
    name = name ? name+1 : path;
    if (bundle >= 0 && strcmp(name, "video.h265")) {
        for (unsigned i=1; i<sizeof(channels)/sizeof(channels[0]); ++i)
            if (!strcmp(name, channels[i])) return attach(fcntl(bundle, F_DUPFD_CLOEXEC, 4), mode, i);
        errno = EINVAL;
        return NULL;
    }
    return attach(open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666), mode, 0);
}

FILE *record_status_stream(void)
{
    struct stat st;
    if (bundle >= 0) return record_open("status.log","w");
    if (fstat(STDOUT_FILENO, &st)) return NULL;
    if (!S_ISREG(st.st_mode)) return stdout;
    if (fflush(stdout)) return NULL;
    return attach(fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 3), "w", 0);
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
    if (bundle >= 0) {
        if (!err) {
            unsigned char end[8];
            struct iovec vec = {end, frame_block(end, 0, NULL, 0)};
            err = writer_send(bundle, &vec, 1);
        }
        if (close(bundle) && !err) err = errno;
        bundle = -1;
        flight_mode(0);
    }
    int sync_error = batch_ms ? confirm_batches() : writer_sync(directory);
    if (sync_error && !err) err = sync_error;
    for (int i = 0; i < count; i++)
        if (close(outputs[i].fd) < 0 && !err) err = errno;
    close(directory);
    directory = -1;
    pthread_cond_destroy(&ready);
    fprintf(stderr, "vo: record queue peak %zu/%u bytes, %s\n", peak, QUEUE_BYTES,
            err ? strerror(err) : "drained");
    fprintf(stderr, "record: batch_ms=%u sync_ms=%u batches=%u bank_peak=%zu\n",
            batch_ms, sync_ms, batches, bank_peak);
    if (batch_ms) fprintf(stderr, "record: max_batch_age_ms=%.2f\n", max_age_ns / 1e6);
    movie = mapping = NULL;
    writer_report();
    count = stopping = failure = 0;
    head = used = peak = 0;
    if (err) { errno = err; return -1; }
    return 0;
}
