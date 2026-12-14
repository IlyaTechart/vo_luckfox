/** @file rangefinder_main.c
 * @brief Автономный процесс JC02-1. Запуск: rangefinder UART SOCKET RANGE_CSV [--trace-uart].
 */
#define _POSIX_C_SOURCE 200809L
#include "../record/record_ipc.h"
#include "../rangefinder/range_reset.h"
#include "../ipc/range_packet.h"
#include "../rangefinder/range_service.h"
#include "../ipc/range_addr.h"
#include "../rangefinder/range_preview.h"
#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <stdlib.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/file.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    int socket_fd;               ///< Передающий неблокирующий сокет.
    struct sockaddr_un target;   ///< Адрес подписчика VO.
    socklen_t target_len;    ///< Длина адреса подписчика.
    int diagnostic;          ///< Проверка без vo уступает UART при запуске vo.
    int preview;             ///< Публиковать снимки физического UART3.
    FILE *log;                   ///< Журнал с единственным писателем.
    uint64_t session, sequence;  ///< Запуск службы и сквозной номер события.
    uint64_t last_sync;          ///< Монотонная метка предыдущего сброса на диск.
    FILE *raw_log;               ///< Отладочная запись фактических порций UART.
    uint64_t raw_sync_ns;        ///< Время последнего fsync сырого журнала.
    int group_sync;              ///< Общий писатель VO подтверждает файлы этого сеанса.
    int log_failed;              ///< Ошибка записи, приводящая к завершению службы.
} Service;

static volatile sig_atomic_t stop; ///< Запрос завершения.

/** @brief Запрашивает остановку цикла. @param[in] sig Номер сигнала. */
static void on_signal(int sig)
{
    (void)sig;
    stop = 1;
}

/** @brief Проверяет запрос завершения. @return 1 при остановке. */
static int stopping(void) { return stop; }

/** @brief Открыть отладочный журнал рядом с range.csv, при перезапуске продолжить запись.
 * @param[in] csv Путь к основному журналу. @return Принадлежащий службе поток или NULL при ошибке.
 */
static FILE *open_raw_log(const char *csv)
{
    char path[PATH_MAX];
    const char *slash = strrchr(csv, '/');
    size_t prefix = slash ? (size_t)(slash - csv + 1) : 0;
    if (prefix + sizeof("range_uart.log") > sizeof(path)) { errno = ENAMETOOLONG; return NULL; }
    memcpy(path, csv, prefix);
    strcpy(path + prefix, "range_uart.log");
    FILE *f = fopen(path, "a");
    if (!f) return NULL;
    if (fseeko(f, 0, SEEK_END) || (ftello(f) == 0 &&
        fputs("session,mono_ns,direction,bytes,hex\n", f) == EOF)) {
        fclose(f);
        return NULL;
    }
    return f;
}

/** @brief Записать фактические байты tty, включая фрагменты пакета и посторонние данные.
 * @param[in,out] ctx Служба, владеющая файлом. @param[in] ns Время системного вызова.
 * @param[in] direction Направление. @param[in] data Заимствованный буфер. @param[in] size Размер.
 */
static void raw_bytes(void *ctx, uint64_t ns, const char *direction, const uint8_t *data, size_t size)
{
    Service *s = ctx;
    if (!s->raw_log) return;
    fprintf(s->raw_log, "%" PRIu64 ",%" PRIu64 ",%s,%zu,", s->session, ns, direction, size);
    for (size_t i = 0; i < size; ++i) fprintf(s->raw_log, "%02X", data[i]);
    fputc('\n', s->raw_log);
    int failed = ferror(s->raw_log) || fflush(s->raw_log);
    if (!failed && !s->group_sync && ns - s->raw_sync_ns >= 1000000000) {
        failed = fsync(fileno(s->raw_log));
        s->raw_sync_ns = ns;
    }
    if (failed) {
        if (fileno(s->raw_log) < 0) s->log_failed = 1;
        perror("rangefinder: write range_uart.log");
        fclose(s->raw_log);
        s->raw_log = NULL;
    }
}

/** @brief Отправляет событие до записи на диск; отсутствие подписчика допускается.
 * @param[in,out] ctx Состояние службы. @param[in] e Событие текущей итерации UART.
 */
static void publish(void *ctx, const RangeEvent *e)
{
    Service *s = ctx;
    unsigned kind = !strcmp(e->kind,"RX") ? 1 : !strcmp(e->kind,"TX") ? 3 : 2;
    uint8_t buf[RANGE_PACKET_SIZE];
    range_packet_encode(buf, kind, s->session, ++s->sequence, e->mono_ns, e->mm, e->result);
    int delivered = !s->diagnostic && s->target_len && sendto(s->socket_fd, buf, sizeof(buf), MSG_DONTWAIT,
                           (struct sockaddr *)&s->target, s->target_len) == sizeof(buf);
    if (s->diagnostic && strcmp(e->result,"closed") &&
        connect(s->socket_fd,(struct sockaddr *)&s->target,s->target_len) == 0)
        stop = 1;
    if (s->preview) range_preview(e);
    if (!s->log) return;
    fprintf(s->log, "%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%s,%s,%d,%d,",
            s->session,s->sequence,e->mono_ns,e->kind,e->result,e->mm,delivered);
    for (size_t i = 0; i < e->length; ++i) fprintf(s->log,"%02X",e->bytes[i]);
    fputc('\n',s->log);
    if (e->mono_ns - s->last_sync >= 1000000000) {
        if (fflush(s->log) || (!s->group_sync && fsync(fileno(s->log)))) s->log_failed = 1;
        s->last_sync = e->mono_ns;
    }
    if (ferror(s->log) || s->log_failed) {
        s->log_failed = 1;
        stop = 1;
    }
}

/** @brief Запускает службу; каталог журнала создаёт владелец сеанса.
 * @param[in] argc Число аргументов. @param[in] argv UART, сокет, путь range.csv и необязательный флаг --trace-uart.
 * @return 0 при штатном завершении, 1 при ошибке.
 */
int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--reset")) return range_reset_request("/dev/ttyS3");
    Service s = {0};
    s.group_sync = getenv("VO_RECORD_GROUP_SYNC") != NULL;
    int debug = argc == 5 && !strcmp(argv[4], "--trace-uart");
    int logfd = -1;
    if (argc == 5 && !debug) {
        char *end;
        long fd = strtol(argv[4], &end, 10);
        if (!*end && fd > 3 && fd <= INT_MAX) logfd = (int)fd;
    }
    if ((argc != 4 && !debug && logfd < 0) || strlen(argv[2]) >= sizeof(s.target.sun_path)) {
        fprintf(stderr,"usage: rangefinder UART SOCKET RANGE_CSV [--trace-uart]\n");
        return 1;
    }
    s.socket_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (s.socket_fd < 0) { perror("socket"); return 1; }
    s.diagnostic = !strcmp(argv[2], "-");
    s.target_len = range_address(&s.target, s.diagnostic ? RANGE_SOCKET : argv[2]);
    s.preview = !strcmp(argv[1], "/dev/ttyS3");
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    s.session = (uint64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
    signal(SIGALRM,on_signal);
    signal(SIGINT,on_signal);
    signal(SIGTERM,on_signal);
    if (logfd >= 0) {
        s.group_sync = 1;
        if (record_client_begin(logfd)) return 1;
        s.log = record_client_open(REC_RANGE);
        if (!s.log) return 1;
        fputs("session,seq,mono_ns,kind,result,mm,ipc_sent,hex\n",s.log);
    } else if (strcmp(argv[3], "-")) {
        s.log = fopen(argv[3],"a");
        if (!s.log || flock(fileno(s.log), LOCK_EX | LOCK_NB) || fseeko(s.log,0,SEEK_END)) { perror(argv[3]); return 1; }
        if (ftello(s.log) == 0) fputs("session,seq,mono_ns,kind,result,mm,ipc_sent,hex\n",s.log);
    }
    if (s.log && (debug || access("/userdata/range_uart_debug.enable", F_OK) == 0)) {
        if (logfd >= 0) {
            s.raw_log = record_client_open(REC_RAW);
            if (s.raw_log) fputs("session,mono_ns,direction,bytes,hex\n",s.raw_log);
        } else s.raw_log = open_raw_log(argv[3]);
        if (!s.raw_log) perror("rangefinder: open range_uart.log");
    }
    range_run(argv[1],stopping,publish,s.raw_log ? raw_bytes : NULL,&s);
    if (s.raw_log) {
        if (fflush(s.raw_log) || (logfd < 0 && fsync(fileno(s.raw_log)))) {
            perror("rangefinder: sync range_uart.log");
            s.log_failed = 1;
        }
        if (fclose(s.raw_log)) { perror("rangefinder: close range_uart.log"); s.log_failed = 1; }
    }
    if (s.log && (fflush(s.log) || (logfd < 0 && fsync(fileno(s.log))))) s.log_failed = 1;
    if (s.log && fclose(s.log)) s.log_failed = 1;
    if (logfd >= 0 && record_client_end(s.log_failed)) s.log_failed = 1;
    close(s.socket_fd);
    if (s.log_failed) fprintf(stderr,"rangefinder: failed to write %s\n",argv[3]);
    return s.log_failed;
}
