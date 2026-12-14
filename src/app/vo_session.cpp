/** @file vo_session.cpp
 * @brief Управление сеансом vo для автозаписи, ручного запуска и просмотра через SSH.
 */
#include "vo_session.h"
#include "../record/record_ipc.h"
#include "../record/record_io.h"
#include "../hw/m01.h"
#include "../flight_controller/fc_client.h"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

bool VoSession::acquire(const char *lock_path, const char *directory)
{
    if (lock_fd >= 0) return false;
    int fd = open(lock_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) { perror(lock_path); return false; }
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        fprintf(stderr, "vo: session lock %s: %s\n", lock_path, strerror(errno));
        close(fd);
        return false;
    }
    if (*directory) {
        const char *outputs[] = {"flight.bin", "video.h265", "video.h264", "video_index.csv", "frames.csv", "track.csv",
                                 "points.bin", "range.csv", "mav.csv", "gps_track.csv", "imu.csv"};
        for (const char *name : outputs) {
            std::string output = std::string(directory) + "/" + name;
            struct stat st;
            if (lstat(output.c_str(), &st) == 0 || errno != ENOENT) {
                fprintf(stderr, "vo: cannot start a new recording at %s\n", output.c_str());
                close(fd);
                return false;
            }
        }
    }
    // fd 3 занят FC02 после exec. Дескриптор блокировки сохраняет номер во всех трёх процессах.
    lock_fd = fcntl(fd, F_DUPFD_CLOEXEC, 4);
    close(fd);
    if (lock_fd < 0) { perror("duplicate session lock"); return false; }
    rec_dir = directory;
    return true;
}

bool VoSession::start_sensors(const char *range_uart, const char *endpoint,
                              const char *fc_uart, int baud, int roll, int pitch)
{
    if (lock_fd < 0 || range_started || fc_started) return fc_started;
    std::string range_log = rec_dir.empty() ? "-" : rec_dir + "/range.csv";
    range_started = strcmp(fc_uart, range_uart) != 0 &&
                    m01_start(range_uart, endpoint, range_log.c_str(), lock_fd) == 0;
    if (!range_started) fprintf(stderr, "vo: rangefinder unavailable (UART conflict or IPC error)\n");
    if (*fc_uart) {
        fc_started = fc_start(fc_uart, baud, roll, pitch, rec_dir.c_str(), lock_fd) == 0;
        if (!fc_started) fprintf(stderr, "vo: cannot start flight controller IPC client\n");
    }
    return fc_started;
}

void VoSession::stop_sensors()
{
    if (fc_started) fc_stop();
    if (range_started) m01_stop();
    fc_started = range_started = false;
#ifdef VO_RECORD_IO
    record_links_stop();
#endif
}

VoSession::~VoSession()
{
    stop_sensors();
#ifdef VO_RECORD_IO
    // При раннем выходе из main блокировку нельзя отдавать до завершения писателя.
    if (record_finish()) perror("vo: finish recording");
#endif
    if (lock_fd >= 0) close(lock_fd);
}
