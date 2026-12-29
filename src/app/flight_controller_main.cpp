/** @file flight_controller_main.cpp
 * @brief Сбор телеметрии ФК для vo. Один поток владеет UART, MAVLink, журналами и сокетом FC04.
 */
#include "../record/record_ipc.h"
#include "../hw/mavlink_rx.h"
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static uint32_t sequence;
static volatile sig_atomic_t stopped;

/** @brief Запрашивает штатное закрытие журналов. @param[in] sig Номер сигнала. */
static void stop(int sig) { (void)sig; stopped=1; }

/** @brief Освобождает унаследованные файлы vo, включая видео, устройства и блокировку автозапуска.
 * @param[in] lease Блокировка текущей записи или -1.
 * @param[in] logfd Канал журналов или -1 при самостоятельной записи.
 * @return Истина, если каталог дескрипторов доступен.
 */
static bool close_inherited(int lease,int logfd)
{
    DIR *d=opendir("/proc/self/fd");
    if (!d) return false;
    while (dirent *e=readdir(d)) {
        int fd=atoi(e->d_name);
        if (fd>FC_CHANNEL && fd!=lease && fd!=logfd && fd!=dirfd(d)) close(fd);
    }
    closedir(d);
    return true;
}

/** @brief Публикует полный снимок без ожидания читателя.
 * @param[in] state Состояние MAVLink. @param[in] stamp Время CLOCK_MONOTONIC, с.
 */
static void publish(const FcTelemetry &state,double stamp)
{
    FcPacket p={FC_VERSION,++sequence,stamp,state};
    if (send(FC_CHANNEL,&p,sizeof(p),MSG_DONTWAIT|MSG_NOSIGNAL)<0 &&
        errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR) stopped=1;
}

/** @brief Открывает журнал в конце существующей записи при перезапуске.
 * @param[in] directory Каталог полёта или пустая строка. @param[in] name Имя CSV.
 * @return Поток для добавления или NULL, если журнал отключён или недоступен.
 */
static FILE *open_log(const char *directory,const char *name)
{
    if (!*directory) return nullptr;
    std::string path=std::string(directory)+"/"+name;
    FILE *f=fopen(path.c_str(),"a");
    if (!f) perror(path.c_str());
    return f;
}

/** @brief Запускает приём до закрытия родительского сокета, потери UART или SIGTERM.
 * @param[in] argc Число аргументов. @param[in] argv UART, бод, знаки, каталог, эпоха.
 * @return Код завершения процесса.
 */
int main(int argc,char **argv)
{
    int type=0;
    socklen_t len=sizeof(type);
    if ((argc<7 || argc>9) || getsockopt(FC_CHANNEL,SOL_SOCKET,SO_TYPE,&type,&len) || type!=SOCK_SEQPACKET) {
        fprintf(stderr,"usage: flight_controller DEV BAUD ROLL_SIGN PITCH_SIGN DIR EPOCH (socket on fd 3)\n");
        return 2;
    }
    int logfd=argc==9 ? atoi(argv[8]) : -1;
    if (!close_inherited(argc>=8 ? atoi(argv[7]) : -1,logfd)) return 1;
    signal(SIGINT,stop);
    signal(SIGTERM,stop);
    mav_set_signs(atoi(argv[3]),atoi(argv[4]));
    if (mav_open(argv[1],atoi(argv[2]),strtoul(argv[6],nullptr,10))) return 1;
    if (logfd>=0 && record_client_begin(logfd)) return 1;
    FILE *log=logfd>=0 ? record_client_open(REC_MAV) : open_log(argv[5],"mav.csv");
    FILE *gps=logfd>=0 ? record_client_open(REC_GPS) : open_log(argv[5],"gps_track.csv");
    FILE *imu=nullptr;
    if (getenv("VO_RECORD_IMU"))
        imu=logfd>=0 ? record_client_open(REC_IMU) : open_log(argv[5],"imu.csv");
    mav_set_imu_log(imu);
    mav_set_log(log);
    mav_set_gps_log(gps);
    mav_on_sample(publish);
    // Имитатор на PTY не должен подменять телеметрию и удалять файл работающего борта.
    const bool live=!getenv("VO_NO_LIVE");
    double last_live=-1;
    while (!stopped && mav_poll(100,FC_CHANNEL)==0) {
        OdometryPacket latest{};
        // При отставании UART отправляем только самую свежую позу. Ограничение
        // числа чтений оставляет время на входящие ATTITUDE и TIMESYNC.
        for (int i=0;i<32;++i) {
            OdometryPacket packet{};
            const ssize_t n=recv(FC_CHANNEL,&packet,sizeof(packet),MSG_DONTWAIT|MSG_TRUNC);
            if (n<0 && (errno==EAGAIN || errno==EWOULDBLOCK || errno==EINTR)) break;
            if (n<=0) { stopped=1; break; }
            if (n==sizeof(packet) && packet.version==ODOM_VERSION) latest=packet;
            // Позиция заменяет предыдущую, а каждый относительный шаг уникален.
            if (n==sizeof(VisionDeltaPacket)) {
                VisionDeltaPacket delta{};
                memcpy(&delta,&packet,sizeof(delta));
                if (delta.version==DELTA_VERSION || delta.version==GROUND_VERSION ||
                    delta.version==DISARMED_GROUND_VERSION) mav_send_delta(delta);
            }
        }
        if (!stopped && latest.version) mav_send_odometry(latest);
        timespec ts;
        clock_gettime(CLOCK_MONOTONIC,&ts);
        double t=ts.tv_sec+ts.tv_nsec*1e-9;
        if (t-last_live>=.2) {
            FcTelemetry state;
            mav_get(&state);
            publish(state,t);
            if (live) mav_write_live(MAV_LIVE_PATH,"vo");
            last_live=t;
        }
    }
    if (live) unlink(MAV_LIVE_PATH);
    mav_close();
    int failed=0;
    FILE *files[]={log,gps,imu};
    for (FILE *file: files) {
        if (!file) continue;
        if (ferror(file)) failed=1;
        if (fclose(file)) failed=1;
    }
    if (logfd>=0 && record_client_end(failed)) return 1;
    return failed;
}
