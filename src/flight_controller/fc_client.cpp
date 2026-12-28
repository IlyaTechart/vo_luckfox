/** @file fc_client.cpp
 * @brief Получение FC04 через закрытую пару Unix-сокетов и привязка измерений к кадрам камеры.
 */
#include "../record/record_ipc.h"
#include "fc_history.h"
#include "../ipc/child_stop.h"
#include <sys/prctl.h>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <limits.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

static pthread_t worker; ///< Единственный поток чтения сокета и контроля процесса.
static bool started; ///< Меняет только вызывающий поток fc_start/fc_stop.
static std::atomic<bool> stopping; ///< Запрос завершения потока IPC.
static pthread_mutex_t output_lock=PTHREAD_MUTEX_INITIALIZER; ///< Защита от переиспользования fd при перезапуске.
static int output_fd=-1; ///< Живой конец пары до закрытия процессом наблюдения.

/** @brief Неблокирующая отправка одного решения в процесс UART.
 * @param packet Данные решения. @return Записан весь пакет. */
template<typename Packet> static bool send_solution(const Packet &packet)
{
    if (pthread_mutex_trylock(&output_lock)) return false;
    const bool sent=output_fd>=0 && !stopping.load() &&
        send(output_fd,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL)==sizeof(packet);
    pthread_mutex_unlock(&output_lock);
    return sent;
}

bool fc_send_odometry(const OdometryPacket &packet) { return send_solution(packet); }
bool fc_send_delta(const VisionDeltaPacket &packet) { return send_solution(packet); }

/** @brief Сменить дескриптор до начала приёма или перед закрытием.
 * @param fd Сокет или -1 для запрета передачи. */
static void select_output(int fd)
{
    pthread_mutex_lock(&output_lock);
    output_fd=fd;
    pthread_mutex_unlock(&output_lock);
}
static int lease; ///< Дескриптор сеанса, принадлежит вызывающему до fc_stop.
static std::string executable, uart, speed, roll, pitch, directory;

/** @brief Запускает соседний бинарник. После exec дескриптор 3 принадлежит только поставщику данных.
 * @param[in] channel Дочерний конец пары. @param[in] epoch Начальная эпоха журнала.
 * @return PID дочернего процесса или -1.
 */
static pid_t launch(int channel,unsigned epoch)
{
    int logfd=record_sender(REC_FC);
    char number[24], lease_arg[24], log_arg[24];
    snprintf(log_arg,sizeof(log_arg),"%d",logfd);
    snprintf(lease_arg,sizeof(lease_arg),"%d",lease);
    snprintf(number,sizeof(number),"%u",epoch);
    const char *args[]={executable.c_str(),uart.c_str(),speed.c_str(),roll.c_str(),
                        pitch.c_str(),directory.c_str(),number,lease_arg,logfd>=0 ? log_arg : nullptr,nullptr};
    const pid_t owner=getpid();
    pid_t pid=fork();
    if (pid!=0) return pid;
    // В многопоточном родителе между fork и exec допустимы только async-signal-safe операции.
    signal(SIGTERM,SIG_DFL);
    if (prctl(PR_SET_PDEATHSIG,SIGTERM) || getppid()!=owner) _exit(126);
    if (channel==FC_CHANNEL) {
        if (fcntl(FC_CHANNEL,F_SETFD,0)<0) _exit(126);
    } else if (dup2(channel,FC_CHANNEL)<0) _exit(126);
    if (lease >= 0 && fcntl(lease,F_SETFD,0)<0) _exit(126);
    if (logfd >= 0 && fcntl(logfd,F_SETFD,0)<0) _exit(126);
    execv(args[0],const_cast<char *const *>(args));
    _exit(127);
}

/** @brief Читает до остановки или EOF. Новый процесс всегда получает новую пару сокетов.
 * @param[in] sock Приёмный конец. @param[in,out] epoch Последняя эпоха поставщика.
 */
static void receive(int sock,unsigned &epoch)
{
    uint32_t seq=0;
    while (!stopping.load()) {
        pollfd p={sock,POLLIN,0};
        int ready=poll(&p,1,100);
        if (!ready || (ready<0 && errno==EINTR)) continue;
        if (ready<0 || !(p.revents&POLLIN)) break;
        FcPacket packet{};
        ssize_t n=recv(sock,&packet,sizeof(packet),MSG_TRUNC);
        if (n<0 && errno==EINTR) continue;
        if (n!=sizeof(packet) || packet.version!=FC_VERSION) break;
        fc_history_accept(packet,packet.sequence!=seq+1);
        seq=packet.sequence;
        epoch=packet.data.sync_epoch;
    }
}

/** @brief Контролирует процесс телеметрии и возобновляет его после потери UART.
 * @param[in] unused Не используется. @return NULL после завершения процесса.
 */
static void *supervise(void *unused)
{
    (void)unused;
    unsigned epoch=0;
    while (!stopping.load()) {
        int pair[2];
        if (!socketpair(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0,pair)) {
            pid_t child=launch(pair[1],epoch);
            close(pair[1]);
            if (child>0) {
                select_output(pair[0]);
                receive(pair[0],epoch);
                select_output(-1);
            }
            fc_history_reset();
            close(pair[0]); // EOF позволяет поставщику закончить запись даже при гибели vo.
            if (child>0) {
                int rc = child_stop(child, 200);
                if (rc) fprintf(stderr,"vo: flight_controller forced shutdown, result=%d\n",rc);
                if (rc<0) break; // Не создавать второго владельца того же UART.
            }
        }
        ++epoch;
        if (!stopping.load()) fprintf(stderr,"vo: flight_controller unavailable, retry in 2 s\n");
        for (int i=0;i<20 && !stopping.load();++i) usleep(100000);
    }
    return nullptr;
}

int fc_start(const char *dev,int baud,int rs,int ps,const char *dir,int session_fd)
{
    if (started || !dev || !*dev || !dir) return -1;
    char path[PATH_MAX];
    ssize_t n=readlink("/proc/self/exe",path,sizeof(path));
    if (n<=0 || n>=(ssize_t)sizeof(path)) return -1;
    executable.assign(path,n);
    executable.resize(executable.rfind('/')+1);
    executable+="flight_controller";
    if (access(executable.c_str(),X_OK)) return -1;
    lease=session_fd;
    uart=dev;
    speed=std::to_string(baud);
    roll=std::to_string(rs);
    pitch=std::to_string(ps);
    directory=dir;
    stopping.store(false);
    started=!pthread_create(&worker,nullptr,supervise,nullptr);
    return started ? 0 : -1;
}

void fc_stop()
{
    if (!started) return;
    stopping.store(true);
    pthread_join(worker,nullptr);
    started=false;
}
