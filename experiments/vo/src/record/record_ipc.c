/** @file record_ipc.c
 * @brief Приём журналов двух служб в общий API записи при vo -rec. */
#define _GNU_SOURCE
#include "record_ipc.h"
#include "record_io.h"
#include "flight_codec.h"
#include <stdlib.h>
#include <errno.h>
#include <stdatomic.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <stddef.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/prctl.h>

typedef struct {
    uint32_t pid; ///< Ноль между запусками одной службы.
    uint32_t seq; ///< Следующий ожидаемый пакет, включая маркер конца.
    unsigned headers; ///< Маска заголовков, которые надо пропустить после перезапуска.
} Source;

static const char *const names[REC_FILES] = {
    "mav.csv", "gps_track.csv", "imu.csv", "range.csv", "range_uart.log"
}; ///< Получатель сам определяет путь по номеру канала.
static FILE *logs[REC_FILES]; ///< Принадлежат record_finish до закрытия сеанса.
static int sockets[REC_SERVICES][2]; ///< Приёмник и отправитель на весь сеанс.
static pthread_t reader; ///< Принимает данные обеих служб независимо от писателя.
static atomic_int closing; ///< До остановки родителя EOF означает аварию передачи.
static int started; ///< Меняется до запуска и после остановки производителей.
static char folder[PATH_MAX]; ///< Каталог сеанса.

int record_sender(enum RecordService id)
{
    return started ? sockets[id][1] : -1;
}

/** @brief Проверить порядок сообщений, отделить повторный заголовок и передать данные писателю.
 * @param s Состояние службы. @param id Номер службы. @param m Пакет. @param n Размер текста.
 * @return 0 или код ошибки. */
static int accept_packet(Source *s, int id, const RecordMessage *m, size_t n)
{
    unsigned c = m->channel;
    if (c == REC_BEGIN) {
        if (n || s->pid || !m->pid || m->seq) return EPROTO;
        s->pid = m->pid;
        s->seq = 1;
        s->headers = 0;
        for (unsigned i = 0; i < REC_FILES; ++i)
            if (logs[i]) s->headers |= 1u << i;
        return 0;
    }
    if (!s->pid || s->pid != m->pid || m->seq != s->seq++) return EPROTO;
    if (c == REC_END && !n) { s->pid = 0; return 0; }
    if (!n || c >= REC_FILES || (id == REC_FC) != (c < REC_RANGE)) return EPROTO;
    if (!logs[c]) {
        char path[PATH_MAX];
        if (snprintf(path, sizeof(path), "%s/%s", folder, names[c]) >= (int)sizeof(path))
            return ENAMETOOLONG;
        logs[c] = record_open(path, "w");
        if (!logs[c]) return errno;
    }
    const char *p = m->data;
    if (s->headers & (1u << c)) {
        const char *end = memchr(p, '\n', n);
        if (!end) return 0;
        s->headers &= ~(1u << c);
        n -= end + 1 - p;
        p = end + 1;
    }
    if (fwrite(p, 1, n, logs[c]) != n || fflush(logs[c]) || ferror(logs[c]))
        return errno ? errno : EIO;
    return 0;
}

/** @brief Читать до закрытия обоих входов, включая остатки после SIGTERM.
 * @param unused Не используется. @return NULL. */
static void *receive(void *unused)
{
    (void)unused;
    prctl(PR_SET_NAME, "vo-record-ipc");
    struct pollfd fds[REC_SERVICES];
    Source state[REC_SERVICES] = {0};
    for (int i = 0; i < REC_SERVICES; ++i)
        fds[i] = (struct pollfd){sockets[i][0], POLLIN, 0};
    int left = REC_SERVICES;
    while (left) {
        if (poll(fds, REC_SERVICES, -1) < 0) {
            if (errno == EINTR) continue;
            record_fail(errno);
            break;
        }
        for (int i = 0; i < REC_SERVICES; ++i) {
            if (!fds[i].revents) continue;
            RecordMessage m;
            ssize_t n = recv(fds[i].fd, &m, sizeof(m), MSG_TRUNC);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) {
                if (n < 0 || state[i].pid || !atomic_load(&closing)) record_fail(n < 0 ? errno : EPIPE);
                fds[i].fd = -1;
                --left;
                continue;
            }
            size_t head = offsetof(RecordMessage, data);
            int err = (size_t)n < head || (size_t)n > sizeof(m) ? EPROTO :
                      accept_packet(&state[i], i, &m, n - head);
            if (err) record_fail(err);
        }
    }
    return NULL;
}

int record_links_start(const char *dir)
{
    if (started) { errno = EBUSY; return -1; }
    if (strlen(dir) >= sizeof(folder)) { errno = ENAMETOOLONG; return -1; }
    if (setenv("VO_BINARY_LOG", flight_binary() ? "1" : "0", 1)) return -1;
    atomic_store(&closing, 0);
    strcpy(folder, dir);
    memset(logs, 0, sizeof(logs));
    int count = 0, err = 0;
    for (int i = 0; i < REC_SERVICES; ++i) {
        if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets[i])) {
            err = errno;
            break;
        }
        ++count;
        // В дочернем процессе дескриптор 3 зарезервирован для телеметрии.
        if (sockets[i][1] <= 3) {
            int fd = fcntl(sockets[i][1], F_DUPFD_CLOEXEC, 4);
            if (fd < 0) { err = errno; break; }
            close(sockets[i][1]);
            sockets[i][1] = fd;
        }
    }
    if (!err) err = pthread_create(&reader, NULL, receive, NULL);
    if (err) {
        for (int i = 0; i < count; ++i) {
            close(sockets[i][0]);
            close(sockets[i][1]);
        }
        errno = err;
        return -1;
    }
    started = 1;
    return 0;
}

void record_links_stop(void)
{
    if (!started) return;
    atomic_store(&closing, 1);
    for (int i = 0; i < REC_SERVICES; ++i) {
        // После остановки поставщиков дочитать очередь до EOF даже при унаследованной копии fd.
        shutdown(sockets[i][1], SHUT_WR);
        close(sockets[i][1]);
    }
    pthread_join(reader, NULL);
    for (int i = 0; i < REC_SERVICES; ++i) close(sockets[i][0]);
    started = 0;
}
