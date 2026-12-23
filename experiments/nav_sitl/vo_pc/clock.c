/** @file clock.c
 * @brief Монотонные часы UART по времени симулятора. Только для VO и UART стенда. */
#include <fcntl.h>
#include <stdint.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include <stdlib.h>

static const uint64_t *shared_us; ///< Шкала экспозиций, мкс. Родитель двигает время на каждом такте SITL.
extern int __real_clock_gettime(clockid_t id, struct timespec *ts);

/** @brief Подключает файл часов после запуска в каталоге конкретного прогона. */
__attribute__((constructor)) static void attach_clock(void)
{
    if (!getenv("VO_SIM_CLOCK")) return;
    int fd=open("clock.us", O_RDONLY | O_NOFOLLOW);
    if (fd<0 || lseek(fd,0,SEEK_END)!=8) _exit(115);
    shared_us=mmap(NULL,8,PROT_READ,MAP_SHARED,fd,0);
    close(fd);
    if (shared_us==MAP_FAILED) _exit(116);
}

/** @brief Подменяет только монотонное время в экспериментальном получателе.
 * @param id Тип часов. @param[out] ts Время. @return Код системного вызова. */
int __wrap_clock_gettime(clockid_t id,struct timespec *ts)
{
    if (id!=CLOCK_MONOTONIC || !shared_us) return __real_clock_gettime(id,ts);
    const uint64_t us=__atomic_load_n(shared_us,__ATOMIC_ACQUIRE);
    ts->tv_sec=us/1000000;
    ts->tv_nsec=1000*(us%1000000);
    return 0;
}
