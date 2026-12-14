/** @file record_writer.c
 * @brief Передача блоков Linux и статистика времени. Запуск через vo -rec. */
#define _GNU_SOURCE
#include "record_writer.h"
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    uint64_t calls; ///< Вызовы, включая повторные.
    uint64_t total; ///< Суммарное время в наносекундах.
    uint64_t worst; ///< Самое долгое ожидание возврата из ядра.
} Timing;

static Timing writes, syncs; ///< Доступ только из писателя и после join.
static uint64_t bytes; ///< Успешно переданные байты.
static uint64_t largest; ///< Максимум за один системный вызов.
static uint64_t last_sync, max_interval; ///< Фактические интервалы подтверждения.

uint64_t writer_now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

void writer_reset(void)
{
    writes = syncs = (Timing){0};
    bytes = largest = max_interval = 0;
    last_sync = writer_now();
}

/** @brief Учесть вызов без печати на горячем пути.
 * @param stat Счётчики операции. @param dt Продолжительность в наносекундах. */
static void measure(Timing *stat, uint64_t dt)
{
    stat->calls++;
    stat->total += dt;
    if (dt > stat->worst) stat->worst = dt;
}

int writer_send(int fd, struct iovec *vec, int count)
{
    while (count) {
        uint64_t start = writer_now();
        ssize_t n = count == 1 ? write(fd, vec->iov_base, vec->iov_len) : writev(fd, vec, count);
        int err = errno;
        measure(&writes, writer_now() - start);
        if (n < 0 && err == EINTR) continue;
        if (n <= 0) return n ? err : EIO;
        bytes += n;
        if ((uint64_t)n > largest) largest = n;
        // Короткая запись может остановиться посередине любого фрагмента.
        while (count && (size_t)n >= vec->iov_len) {
            n -= vec->iov_len;
            ++vec;
            --count;
        }
        if (n) {
            vec->iov_base = (char *)vec->iov_base + n;
            vec->iov_len -= n;
        }
    }
    return 0;
}

int writer_sync(int dir)
{
    for (;;) {
        uint64_t start = writer_now();
        long rc = syscall(SYS_syncfs, dir);
        int err = errno;
        uint64_t now = writer_now();
        measure(&syncs, now - start);
        if (rc < 0 && err == EINTR) continue;
        if (rc < 0) return err;
        if (now - last_sync > max_interval) max_interval = now - last_sync;
        last_sync = now;
        return 0;
    }
}

void writer_report(void)
{
    fprintf(stderr, "record: writes=%" PRIu64 " bytes=%" PRIu64 " max_bytes=%" PRIu64
            " write_ms=%.2f max_write_ms=%.2f syncs=%" PRIu64
            " sync_ms=%.2f max_sync_ms=%.2f max_sync_interval_ms=%.2f\n",
            writes.calls, bytes, largest, writes.total / 1e6, writes.worst / 1e6,
            syncs.calls, syncs.total / 1e6, syncs.worst / 1e6, max_interval / 1e6);
}
