/**
 * @file mmc_watch.c
 * @brief Паузы eMMC на одноядерном RV1106. Запуск на плате
 *        mmc_watch 150 51 [/путь/debugfs/mmc0/regs]. CSV перенаправить на ПК.
 *        Для орто-ФК доступен режим mmc_watch 180 51 --cpu PID TID_PREP TID_IO.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/** @brief Время Linux на той же шкале, что и capture_ns.
 * @return Секунды с момента загрузки. */
static double now_s(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) {
        perror("clock_gettime");
        exit(1);
    }
    return (double)t.tv_sec + t.tv_nsec * 1e-9;
}

/** @brief Открыть счётчик заново для свежего снимка.
 * @param path Путь в procfs, sysfs или debugfs.
 * @return Открытый файл. При ошибке завершить наблюдение. */
static FILE *open_counter(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        perror(path);
        exit(1);
    }
    return f;
}

/** @brief Проверить числовой аргумент.
 * @param arg Длительность, номер прерывания или потока.
 * @return Целое число в допустимых пределах или 0 при ошибке. */
static int number(const char *arg)
{
    char *end = NULL;
    long value = strtol(arg, &end, 10);
    return !*end && value > 0 && value <= 86400 ? (int)value : 0;
}

/** @brief Считать тики одного потока. В /proc/PID/stat учитывались бы все потоки.
 * @param pid Номер процесса VO.
 * @param tid Номер потока.
 * @param ticks Тики в пользовательском коде и в ядре.
 * @return 0 при успехе, -1 при неправильном формате. */
static int thread_ticks(int pid, int tid, unsigned long long ticks[2])
{
    char path[128], line[1024];
    snprintf(path, sizeof(path), "/proc/%d/task/%d/stat", pid, tid);
    FILE *f = open_counter(path);
    char *row = fgets(line, sizeof(line), f);
    fclose(f);
    // Имя потока во втором поле само может содержать пробелы и скобки.
    char *end = row ? strrchr(row, ')') : NULL;
    if (!end)
        return -1;
    char *field = strtok(end + 1, " ");
    for (int n = 3; n < 14 && field; ++n)
        field = strtok(NULL, " ");
    char *sys = field ? strtok(NULL, " ") : NULL;
    return sys && sscanf(field, "%llu", ticks) == 1 &&
           sscanf(sys, "%llu", ticks + 1) == 1 ? 0 : -1;
}

/** @brief Дополнить снимок счётчиками ЦП, потока ФК, подготовки и ожиданием писателя.
 * @param pid Номер процесса VO и его основного потока.
 * @param prep Поток vo-phase-prep.
 * @param writer Поток vo-record-io.
 * @return 0 при успехе или -1 при ошибке. */
static int cpu_sample(int pid, int prep, int writer)
{
    unsigned long long vo[2], image[2], cpu[7], tasklet;
    if (thread_ticks(pid, pid, vo) || thread_ticks(pid, prep, image))
        return -1;
    FILE *f = open_counter("/proc/stat");
    int n = fscanf(f, "cpu %llu %llu %llu %llu %llu %llu %llu",
                   cpu, cpu + 1, cpu + 2, cpu + 3, cpu + 4, cpu + 5, cpu + 6);
    fclose(f);
    if (n != 7)
        return -1;

    // dw-mci вызывает отложенный обработчик. Счётчик общий для всех устройств.
    char line[256];
    f = open_counter("/proc/softirqs");
    int found = 0;
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, " TASKLET: %llu", &tasklet) == 1) {
            found = 1;
            break;
        }
    }
    fclose(f);
    if (!found)
        return -1;
    char path[128], state[128];
    snprintf(path, sizeof(path), "/proc/%d/task/%d/wchan", pid, writer);
    f = open_counter(path);
    n = fscanf(f, "%127s", state);
    fclose(f);
    if (n != 1)
        return -1;
    return printf(",%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%s,%.6f",
                  vo[0], vo[1], image[0], image[1], cpu[0], cpu[1], cpu[2], cpu[3],
                  cpu[4], cpu[5], cpu[6], tasklet, state, now_s()) < 0 ? -1 : 0;
}

/** @brief Считать счётчики, сохранив границы каждого опроса на случай вытеснения.
 * @param argc Количество аргументов с именем программы.
 * @param argv Время, IRQ dw-mci, затем путь к регистрам либо --cpu и номера потоков.
 * @return 0 при успехе, 1 при ошибке чтения или вывода, 2 при неверных аргументах. */
int main(int argc, char **argv)
{
    const int cpu = argc == 7 && !strcmp(argv[3], "--cpu");
    const int regs_enabled = argc == 4 && strcmp(argv[3], "--cpu");
    const int pid = cpu ? number(argv[4]) : 0;
    const int prep = cpu ? number(argv[5]) : 0;
    const int writer = cpu ? number(argv[6]) : 0;
    if ((argc != 3 && !regs_enabled && !cpu) || !number(argv[1]) || !number(argv[2]) ||
        (cpu && (!pid || !prep || !writer || pid == prep || pid == writer || prep == writer))) {
        fprintf(stderr, "Usage: mmc_watch SECONDS IRQ [MMC_REGS | --cpu PID TID_PREP TID_IO]\n");
        return 2;
    }
    char path[128];
    snprintf(path, sizeof(path), "/sys/kernel/irq/%d/per_cpu_count", number(argv[2]));
    const double end = now_s() + number(argv[1]);
    printf("begin_s,irq_s,end_s,irq_count,writes,sectors_written,in_flight,flushes,cmd,busy");
    puts(cpu ? ",vo_user,vo_sys,prep_user,prep_sys,user,nice,sys,idle,iowait,irq,softirq,tasklet,wchan,finish_s" : "");
    while (now_s() < end) {
        const double begin = now_s();
        int cmd = -1, busy = -1;
        // Чтение регистров будит контроллер. По умолчанию достаточно счётчиков.
        if (regs_enabled) {
            unsigned status, command;
            FILE *regs = open_counter(argv[3]);
            int n = fscanf(regs, "STATUS: %x RINTSTS: %*x CMD: %x", &status, &command);
            fclose(regs);
            if (n != 2) {
                fprintf(stderr, "Unexpected dw-mci registers\n");
                return 1;
            }
            cmd = command & 63;
            busy = (status >> 9) & 1;
        }

        FILE *irq = open_counter(path);
        unsigned long long count;
        int n = fscanf(irq, "%llu", &count);
        double instant = now_s();
        fclose(irq);
        if (n != 1) {
            fprintf(stderr, "Unexpected IRQ counter\n");
            return 1;
        }

        FILE *stat = open_counter("/sys/block/mmcblk0/stat");
        unsigned long long s[17];
        // Linux 5.10 публикует завершённые записи, сектора и сбросы кэша отдельно.
        for (int i = 0; i < 17; ++i) {
            if (fscanf(stat, "%llu", &s[i]) != 1) {
                fprintf(stderr, "Unexpected mmcblk0 counters\n");
                fclose(stat);
                return 1;
            }
        }
        fclose(stat);
        if (printf("%.6f,%.6f,%.6f,%llu,%llu,%llu,%llu,%llu,%d,%d",
                   begin, instant, now_s(), count, s[4], s[6], s[8], s[15], cmd, busy) < 0)
            return 1;
        if (cpu && cpu_sample(pid, prep, writer)) {
            fprintf(stderr, "Cannot read CPU counters\n");
            return 1;
        }
        if (putchar('\n') == EOF)
            return 1;
        // При чтении procfs опрашиваем реже, чтобы меньше занимать процессор.
        usleep(cpu ? 20000 : 10000);
    }
    return fflush(stdout) ? 1 : 0;
}
