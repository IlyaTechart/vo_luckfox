/** @file m01.c
 * @brief UART JC02-1, 9600 8N1. Публикует время приёма и дальность в /tmp/m01_live.
 */
#define _DEFAULT_SOURCE
#include "m01.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static M01History history; ///< История для кадров камеры, отдельная от файла веб-интерфейса.
static pthread_mutex_t history_lock = PTHREAD_MUTEX_INITIALIZER; ///< Защищает снимок истории.

void m01_frame_history(double frame_time, M01History *out)
{
    pthread_mutex_lock(&history_lock);
    *out = history;
    pthread_mutex_unlock(&history_lock);
    while (out->count && out->samples[out->count - 1].t > frame_time) --out->count;
}

/** @brief Добавляет результат UART в историю; ответы одного чтения имеют общую метку.
 * @param[in] stamp Монотонное время приёма. @param[in] mm Дальность или -1.
 */
static void remember(double stamp, int mm)
{
    pthread_mutex_lock(&history_lock);
    if (history.count && history.samples[history.count - 1].t == stamp) --history.count;
    if (history.count == M01_HISTORY_SIZE) {
        --history.count;
        memmove(history.samples, history.samples + 1, history.count * sizeof(M01Reading));
    }
    history.samples[history.count++] = (M01Reading){stamp, mm};
    pthread_mutex_unlock(&history_lock);
}

static pthread_t worker;             ///< Поток единственного экземпляра приёмника.
static atomic_int stopping;          ///< Запрос завершения от владельца.
static const char live[] = "/tmp/m01_live"; ///< Снимок в tmpfs для вкладки «Плата».
static const uint8_t continuous[] = {0xAE, 0xA7, 0x04, 0x00, 0x0E, 0x12, 0xBC, 0xBE}; ///< Непрерывные измерения.

/** @brief Время с загрузки платы, совместимое с /proc/uptime. @return Секунды. */
static double boot_time(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/** @brief Атомарно публикует один ответ, включая случай отсутствия отражения.
 * @param[in] stamp Время приёма на плате. @param[in] mm Дальность в мм или -1 без отражения.
 */
static void publish(double stamp, int mm)
{
    FILE *out = fopen("/tmp/m01_live.new", "w");
    if (!out) return;
    int ok = fprintf(out, "%.3f %d\n", stamp, mm);
    if (fclose(out) == 0 && ok > 0) rename("/tmp/m01_live.new", live);
}

/** @brief Ограниченный журнал одного владельца UART, время от загрузки в секундах. */
typedef struct {
    char tx[128];       ///< Последняя переданная команда сохраняется при непрерывном RX.
    char rx[12][128];   ///< Последние ответы в порядке приёма.
    unsigned next;      ///< Индекс следующей записи RX.
} M01Trace;

/** @brief Публикует снимок журнала в tmpfs после передачи команды или разбора ответа.
 * @param[in,out] trace Журнал потока UART. @param[in] tx Признак передачи.
 * @param[in] bytes Байты пакета. @param[in] len Длина пакета (до 27 байт).
 * @param[in] result Результат разбора. @param[in] mm Декодированная дальность или -1.
 */
static void trace_packet(M01Trace *trace, int tx, const uint8_t *bytes, size_t len,
                         const char *result, int mm)
{
    char *line = tx ? trace->tx : trace->rx[trace->next];
    if (!tx) trace->next = (trace->next + 1) % 12;
    int used = snprintf(line, 128, "%.3f %s %s %d", boot_time(), tx ? "TX" : "RX", result, mm);
    for (size_t i = 0; i < len; ++i)
        used += snprintf(line + used, 128 - used, " %02X", bytes[i]);
    FILE *out = fopen("/tmp/m01_trace.new", "w");
    if (!out) return;
    if (*trace->tx) fprintf(out, "%s\n", trace->tx);
    for (unsigned i = 0; i < 12; ++i) {
        const char *row = trace->rx[(trace->next + i) % 12];
        if (*row) fprintf(out, "%s\n", row);
    }
    if (fclose(out) == 0) rename("/tmp/m01_trace.new", "/tmp/m01_trace");
}

/** @brief Ищет кадр в начале буфера.
 * @param[in] b Принятые байты. @param[in] n Число байтов.
 * @param[out] mm Дальность, -1 без отражения, -2 если измерения нет.
 * @param[out] result Код события диагностики или NULL для неполного пакета и шума.
 * @param[out] length Полная длина распознанного пакета, включая ошибочный.
 * @return Число обработанных байтов или 0 при неполном кадре.
 */
static size_t parse(const uint8_t *b, size_t n, int *mm, const char **result, size_t *length)
{
    *result = NULL;
    *length = 0;
    *mm = -2;
    if (b[0] != 0xAE) return 1;
    if (n < 2) return 0;
    if (b[1] != 0xA7) return 1;
    if (n < 3) return 0;
    if (b[2] != 4 && b[2] != 0x17) return 1;
    size_t len = b[2] + 4u;
    if (n < len) return 0;
    *length = len;
    if (b[len - 2] != 0xBC || b[len - 1] != 0xBE) {
        *result = "footer";
        return 1;
    }
    uint8_t sum = 0;
    for (size_t i = 2; i < len - 3; ++i) sum += b[i];
    if (sum != b[len - 3]) {
        *result = "checksum";
        return 1;
    }
    *result = "other";
    if (b[3] != 0) return len;
    if (len == 8) {
        if (b[4] == 0x8E || b[4] == 0x0E) {
            *result = b[4] == 0x8E ? "ack" : "no_value";
            *mm = -1;
        }
        return len;
    }
    if (b[4] != 0x85) return len;
    /* MMSG: прямая дальность в байтах 3–4, единица в байте 19. */
    unsigned raw = ((unsigned)b[7] << 8) | b[8];
    *mm = -1;
    if (b[23] != 1) {
        *result = "unit";
    } else if (!raw || raw > INT16_MAX) {
        *result = "no_value";
    } else {
        *mm = (int)raw * 100;
        *result = "ok";
    }
    return len;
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
 * @param[in] fd Настроенный неблокирующий UART, принадлежит потоку.
 */
static void receive(int fd)
{
    M01Trace trace = {0};
    unlink("/tmp/m01_trace");
    uint8_t buf[256];
    size_t used = 0, sent = sizeof(continuous);
    double retry = 0, last_byte = 0;
    while (!atomic_load(&stopping)) {
        double now = boot_time();
        if (now >= retry && sent == sizeof(continuous)) {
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
                sent += (size_t)n;
                if (sent == sizeof(continuous))
                    trace_packet(&trace, 1, continuous, sent, "continuous9600", -1);
            }
            else if (n < 0 && errno != EAGAIN && errno != EINTR) break;
        }
        if (!(port.revents & POLLIN)) continue;
        now = boot_time();
        if (now - last_byte > 0.1) used = 0;
        ssize_t n = read(fd, buf + used, sizeof(buf) - used);
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (n <= 0) break;
        struct timespec rx;
        clock_gettime(CLOCK_MONOTONIC, &rx);
        double stamp = rx.tv_sec + rx.tv_nsec * 1e-9;
        used += (size_t)n;
        last_byte = now;
        size_t pos = 0;
        while (pos < used) {
            int mm;
            const char *result;
            size_t length;
            size_t consumed = parse(buf + pos, used - pos, &mm, &result, &length);
            if (!consumed) break;
            if (result) trace_packet(&trace, 0, buf + pos, length, result, mm);
            pos += consumed;
            if (mm != -2) {
                remember(stamp, mm);
                publish(now, mm);
                retry = now + 1.5;
            }
        }
        memmove(buf, buf + pos, used - pos);
        used -= pos;
    }
}

/** @brief Даёт UART только одному читателю среди vo и диагностической программы.
 * @param[in] arg Путь tty. @return NULL при остановке.
 */
static void *run(void *arg)
{
    const char *device = arg;
    while (!atomic_load(&stopping)) {
        int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0) {
            if (flock(fd, LOCK_EX | LOCK_NB) == 0 && configure(fd) == 0 && tcflush(fd, TCIFLUSH) == 0) {
                receive(fd);
                pthread_mutex_lock(&history_lock);
                history.count = 0;
                pthread_mutex_unlock(&history_lock);
                unlink(live);
                unlink("/tmp/m01_trace");
            }
            close(fd);
        }
        for (int i = 0; i < 10 && !atomic_load(&stopping); ++i) usleep(100000);
    }
    return NULL;
}

int m01_start(const char *device)
{
    atomic_store(&stopping, 0);
    return pthread_create(&worker, NULL, run, (void *)device);
}

void m01_stop(void)
{
    atomic_store(&stopping, 1);
    pthread_join(worker, NULL);
}
