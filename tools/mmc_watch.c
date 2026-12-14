/**
 * @file mmc_watch.c
 * @brief Паузы eMMC на одноядерном RV1106. Запуск на плате
 *        mmc_watch 150 51 [/путь/debugfs/mmc0/regs]. CSV перенаправить на ПК.
 */
#include <stdio.h>
#include <stdlib.h>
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
 * @param path Путь в sysfs или debugfs.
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
 * @param arg Длительность или номер прерывания.
 * @return Целое число в допустимых пределах или 0 при ошибке. */
static int number(const char *arg)
{
    char *end = NULL;
    long value = strtol(arg, &end, 10);
    return !*end && value > 0 && value <= 86400 ? (int)value : 0;
}

/** @brief Считать счётчики, сохранив границы каждого опроса на случай вытеснения.
 * @param argc Количество аргументов с именем программы.
 * @param argv Время в секундах, IRQ dw-mci и необязательный путь к регистрам.
 * @return 0 при успехе, 1 при ошибке чтения или вывода, 2 при неверных аргументах. */
int main(int argc, char **argv)
{
    if ((argc != 3 && argc != 4) || !number(argv[1]) || !number(argv[2])) {
        fprintf(stderr, "Usage: mmc_watch SECONDS IRQ [MMC_REGS]\n");
        return 2;
    }
    char path[128];
    snprintf(path, sizeof(path), "/sys/kernel/irq/%d/per_cpu_count", number(argv[2]));
    const double end = now_s() + number(argv[1]);
    puts("begin_s,irq_s,end_s,irq_count,writes,sectors_written,in_flight,flushes,cmd,busy");
    while (now_s() < end) {
        const double begin = now_s();
        int cmd = -1, busy = -1;
        // Чтение регистров будит контроллер. По умолчанию достаточно счётчиков.
        if (argc == 4) {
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
        if (printf("%.6f,%.6f,%.6f,%llu,%llu,%llu,%llu,%llu,%d,%d\n",
                   begin, instant, now_s(), count, s[4], s[6], s[8], s[15], cmd, busy) < 0)
            return 1;
        usleep(10000);
    }
    return fflush(stdout) ? 1 : 0;
}
