/** @file range_service.c
 * @brief Разбор пакетов и цикл UART3 для автономного процесса и встроенного приёмника.
 */
#define _DEFAULT_SOURCE
#include "range_service.h"
#include "jc02_protocol.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static const uint8_t continuous[] = {0xAE, 0xA7, 0x04, 0x00, 0x0E, 0x12, 0xBC, 0xBE}; ///< Непрерывные измерения.

/** @brief Общие часы камеры и событий. @return Наносекунды с монотонной эпохи. */
static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
}

/** @brief Настраивает открытый tty в двоичный режим без аппаратного управления потоком.
 * @param[in] fd Дескриптор tty. @return 0 при успехе или -1 при ошибке.
 */
static int configure(int fd)
{
    struct termios tty;
    if (tcgetattr(fd, &tty) < 0) return -1;
    cfmakeraw(&tty);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    if (cfsetispeed(&tty, B9600) || cfsetospeed(&tty, B9600)) return -1;
    return tcsetattr(fd, TCSANOW, &tty);
}

/** @brief Обслуживает UART до отключения или остановки, повторяя запрос после тишины.
 * @param[in] stopping Проверка остановки. @param[in] event Обработчик события.
 * @param[in] raw Приёмник исходных байтов или NULL.
 * @param[in,out] context Данные обработчика.
 * @param[in] fd Настроенный неблокирующий UART, принадлежит потоку.
 */
static void receive(int fd, int (*stopping)(void), void (*event)(void *, const RangeEvent *), RangeRawWriter raw, void *context)
{

    uint8_t buf[256];
    size_t used = 0, sent = sizeof(continuous);
    double retry = 0, last_byte = 0;
    while (!stopping()) {
        double now = (mono_ns() * 1e-9);
        if (now >= retry && sent == sizeof(continuous)) {
            if (retry > 0)
                event(context, &(RangeEvent){"STATUS","timeout",mono_ns(),-2,NULL,0});
            sent = 0;
            retry = now + 1.5;
        }
        struct pollfd port = {fd, POLLIN, 0};
        if (sent < sizeof(continuous)) port.events |= POLLOUT;
        if (poll(&port, 1, 100) < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        if (port.revents & POLLOUT) {
            ssize_t n = write(fd, continuous + sent, sizeof(continuous) - sent);
            if (n > 0) {
                if (raw) raw(context, mono_ns(), "TX", continuous + sent, (size_t)n);
                sent += (size_t)n;
                if (sent == sizeof(continuous))
                    event(context, &(RangeEvent){"TX","continuous9600",mono_ns(),-1,continuous,sent});
            }
            else if (n < 0 && errno != EAGAIN && errno != EINTR) break;
        }
        if (!(port.revents & POLLIN)) continue;
        now = (mono_ns() * 1e-9);
        if (now - last_byte > 0.1) used = 0;
        ssize_t n = read(fd, buf + used, sizeof(buf) - used);
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (n <= 0) break;
        uint64_t stamp = mono_ns();
        if (raw) raw(context, stamp, "RX", buf + used, (size_t)n);
        used += (size_t)n;
        last_byte = now;
        size_t pos = 0;
        while (pos < used) {
            int mm;
            const char *result;
            size_t length;
            size_t consumed = jc02_parse(buf + pos, used - pos, &mm, &result, &length);
            if (!consumed) break;
            if (result) event(context, &(RangeEvent){"RX",result,stamp,mm,buf + pos,length});
            pos += consumed;
            if (mm != -2) {
                retry = now + 1.5;
            }
        }
        memmove(buf, buf + pos, used - pos);
        used -= pos;
    }
}

void range_run(const char *device, int (*stopping)(void),
               void (*event)(void *, const RangeEvent *), RangeRawWriter raw, void *context)
{
    while (!stopping()) {
        const char *status = "unavailable";
        int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0) {
            if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
                status = "busy";
            } else if (configure(fd) == 0 && tcflush(fd, TCIFLUSH) == 0) {
                event(context, &(RangeEvent){"STATUS","opened",mono_ns(),-2,NULL,0});
                receive(fd, stopping, event, raw, context);
                event(context, &(RangeEvent){"STATUS","closed",mono_ns(),-2,NULL,0});
                status = NULL;
            }
            close(fd);
        }
        if (status) event(context, &(RangeEvent){"STATUS",status,mono_ns(),-2,NULL,0});
        for (int i = 0; i < 10 && !stopping(); ++i) usleep(100000);
    }
}
