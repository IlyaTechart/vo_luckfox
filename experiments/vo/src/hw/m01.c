/** @file m01.c
 * @brief Получатель RF v1 для кадров камеры. Единственный владелец UART — rangefinder.
 */
#define _GNU_SOURCE
#include "../record/record_ipc.h"
#include "m01.h"
#include "../ipc/child_stop.h"
#include "../ipc/range_packet.h"
#include "../ipc/range_addr.h"
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static M01History history; ///< Снимок приёмника под mutex.
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static atomic_int stopping;
static pthread_t worker;
static int sock = -1;
static int lease = -1; ///< Получен от VoSession, владелец ждёт m01_stop перед close.
static char executable[PATH_MAX], log_path[PATH_MAX], uart_path[PATH_MAX];
static char address[sizeof(((struct sockaddr_un *)0)->sun_path)];

/** @brief Удаляет измерения при потере непрерывности потока. */
static void clear_history(void)
{
    pthread_mutex_lock(&lock);
    history.count = 0;
    pthread_mutex_unlock(&lock);
}

void m01_frame_history(double frame_time, M01History *out)
{
    pthread_mutex_lock(&lock);
    *out = history;
    pthread_mutex_unlock(&lock);
    while (out->count && out->samples[out->count - 1].t > frame_time) --out->count;
}

/** @brief Записывает проверенный отсчёт с меткой приёма на UART.
 * @param[in] p Сообщение процесса дальномера.
 */
static void remember(const RangePacket *p)
{
    double t = p->ns * 1e-9;
    pthread_mutex_lock(&lock);
    if (history.count && history.samples[history.count - 1].t == t) --history.count;
    if (history.count == M01_HISTORY_SIZE) {
        --history.count;
        memmove(history.samples, history.samples + 1, history.count * sizeof(M01Reading));
    }
    history.samples[history.count++] = (M01Reading){t,p->mm,p->session,p->seq};
    pthread_mutex_unlock(&lock);
}

/** @brief Читает одну датаграмму, отделяя запуски и пропуски.
 * @param[in] child PID владельца данных. @param[in,out] session Последний запуск. @param[in,out] seq Последний номер.
 */
static void receive_one(pid_t child, uint64_t *session, uint64_t *seq)
{
    uint8_t buf[RANGE_PACKET_SIZE + 1];
    struct iovec iov = {buf,sizeof(buf)};
    union { struct cmsghdr align; char data[CMSG_SPACE(sizeof(struct ucred))]; } control;
    struct msghdr msg = {.msg_iov=&iov,.msg_iovlen=1,.msg_control=control.data,
                         .msg_controllen=sizeof(control.data)};
    ssize_t n = recvmsg(sock,&msg,0);
    struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
    if (n < 0 || (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) || !c ||
        c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_CREDENTIALS ||
        c->cmsg_len != CMSG_LEN(sizeof(struct ucred))) return;
    struct ucred sender;
    memcpy(&sender,CMSG_DATA(c),sizeof(sender));
    if (sender.pid != child) return;
    RangePacket p;
    if (!range_packet_decode(buf,(unsigned)n,&p)) return;
    if (p.session < *session || (p.session == *session && p.seq <= *seq)) return;
    if (p.session != *session || p.seq != *seq + 1 || p.kind == 2) clear_history();
    *session = p.session;
    *seq = p.seq;
    if (p.kind != 1) return;
    if (!strcmp(p.result,"ok") && p.mm > 0 && p.mm <= 3276700) remember(&p);
    else if (p.mm == -1) remember(&p);
}

/** @brief Запускает соседний бинарник; при аварии VO ядро завершает дочерний процесс.
 * @return PID или -1 при ошибке fork.
 */
static pid_t launch(void)
{
    pid_t owner = getpid();
    long fd_limit = sysconf(_SC_OPEN_MAX);
    int logfd = record_sender(REC_RF);
    char number[24];
    snprintf(number, sizeof(number), "%d", logfd);
    pid_t pid = fork();
    if (pid != 0) return pid;
    signal(SIGTERM,SIG_DFL); // Закрывает окно между fork и установкой обработчиков после exec.
    if (prctl(PR_SET_PDEATHSIG,SIGTERM) || getppid() != owner) _exit(1);
    if (lease >= 0 && fcntl(lease,F_SETFD,0) < 0) _exit(1);
    if (logfd >= 0 && fcntl(logfd,F_SETFD,0) < 0) _exit(1);
    for (long fd = 3; fd < fd_limit; ++fd) if (fd != lease && fd != logfd) close((int)fd);
    execl(executable,executable,uart_path,address,log_path,logfd >= 0 ? number : (char *)NULL,(char *)NULL);
    _exit(127);
}

/** @brief Поток IPC контролирует только созданного им потомка.
 * @param[in] arg Не используется. @return NULL после завершения потомка.
 */
static void *run(void *arg)
{
    (void)arg;
    pid_t child = -1;
    uint64_t session = 0, seq = 0;
    time_t retry = 0;
    while (!atomic_load(&stopping)) {
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC,&now);
        if (child > 0 && waitpid(child,NULL,WNOHANG) == child) {
            child = -1;
            session = (uint64_t)now.tv_sec * 1000000000 + now.tv_nsec;
            seq = 0;
            clear_history();
            retry = now.tv_sec + 2;
            fprintf(stderr,"vo: rangefinder exited; restarting\n");
        }
        if (child < 0 && now.tv_sec >= retry) {
            child = launch();
            retry = now.tv_sec + 2;
        }
        struct pollfd port = {sock,POLLIN,0};
        if (poll(&port,1,100) > 0 && (port.revents & POLLIN)) receive_one(child,&session,&seq);
    }
    if (child > 0) {
        int rc = child_stop(child, 200);
        if (rc) fprintf(stderr,"vo: rangefinder forced shutdown, result=%d\n",rc);
    }
    return NULL;
}

int m01_start(const char *device, const char *endpoint, const char *log, int session_fd)
{
    struct sockaddr_un target;
    socklen_t len = range_address(&target,endpoint);
    if (!len || endpoint[0] != '@' || strlen(device) >= sizeof(uart_path) ||
        strlen(log) >= sizeof(log_path) || sock >= 0) return -1;
    ssize_t n = readlink("/proc/self/exe",executable,sizeof(executable)-1);
    if (n <= 0 || n >= (ssize_t)sizeof(executable)-1) return -1;
    executable[n] = 0;
    char *base = strrchr(executable,'/') + 1;
    if ((size_t)(base-executable) + sizeof("rangefinder") > sizeof(executable)) return -1;
    strcpy(base,"rangefinder");
    if (access(executable,X_OK)) return -1;
    lease = session_fd;
    strcpy(log_path,log);
    strcpy(uart_path,device);
    strcpy(address,endpoint);
    sock = socket(AF_UNIX,SOCK_DGRAM | SOCK_CLOEXEC,0);
    if (sock < 0) return -1;
    int enabled = 1;
    if (!setsockopt(sock,SOL_SOCKET,SO_PASSCRED,&enabled,sizeof(enabled)) &&
        bind(sock,(struct sockaddr *)&target,len) == 0) {
        clear_history();
        atomic_store(&stopping,0);
        if (!pthread_create(&worker,NULL,run,NULL)) return 0;
    }
    close(sock);
    sock = -1;
    return -1;
}

void m01_stop(void)
{
    if (sock < 0) return;
    atomic_store(&stopping,1);
    pthread_join(worker,NULL);
    close(sock);
    sock = -1;
    clear_history();
}
