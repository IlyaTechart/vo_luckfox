/** @file record_client.c
 * @brief Неблокирующий вывод журналов из службы в общий писатель VO. */
#define _GNU_SOURCE
#include "record_ipc.h"
#include "flight_codec.h"
#include <stdlib.h>
#include <errno.h>
#include <stddef.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static int sender = -1; ///< Наследуется только нужной службой.
static RecordMessage msg; ///< Один пакет на все журналы данного процесса.
static int broken; ///< После ошибки нельзя подтвердить полный журнал.

/** @brief Остановить передачу при переполнении, чтобы писатель увидел обрыв даже в конце.
 * @return -1 с исходной ошибкой. */
static int abort_log(void)
{
    int err = errno;
    broken = 1;
    shutdown(sender, SHUT_WR);
    errno = err;
    return -1;
}

/** @brief Отправить целое сообщение без ожидания диска.
 * @param channel Поток или маркер. @param len Число байт текста. @return 0 или -1. */
static int packet(unsigned channel, size_t len)
{
    if (broken) { errno = EPIPE; return -1; }
    msg.channel = channel;
    size_t bytes = offsetof(RecordMessage, data) + len;
    ssize_t n;
    do n = send(sender, &msg, bytes, MSG_DONTWAIT | MSG_NOSIGNAL);
    while (n < 0 && errno == EINTR);
    if (n != (ssize_t)bytes) return abort_log();
    ++msg.seq;
    return 0;
}

/** @brief Разбить сброс stdio на ограниченные пакеты.
 * @param cookie Номер канала плюс один. @param data Текст. @param len Размер.
 * @return Число переданных байт. */
static ssize_t transmit(void *cookie, const char *data, size_t len)
{
    size_t sent = 0;
    while (sent < len) {
        size_t n = len - sent;
        if (n > sizeof(msg.data)) n = sizeof(msg.data);
        memcpy(msg.data, data + sent, n);
        if (packet((uintptr_t)cookie - 1, n)) break;
        sent += n;
    }
    return sent;
}

int record_client_begin(int fd)
{
    const char *mode = getenv("VO_BINARY_LOG");
    flight_mode(mode && !strcmp(mode,"1"));
    sender = fd;
    broken = 0;
    msg.pid = getpid();
    msg.seq = 0;
    return packet(REC_BEGIN, 0);
}

FILE *record_client_open(enum RecordFile id)
{
    cookie_io_functions_t ops = {.write = transmit};
    FILE *f = fopencookie((void *)(uintptr_t)(id + 1), "w", ops);
    if (!f) abort_log();
    return f;
}

int record_client_end(int failed)
{
    int rc = failed ? abort_log() : packet(REC_END, 0);
    close(sender);
    sender = -1;
    return rc;
}
