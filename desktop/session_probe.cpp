/** @file session_probe.cpp
 * @brief Стенд жизненного цикла vo. Вместо камеры ждёт данные обоих датчиков и сигнал остановки.
 */
#include "../src/app/vo_session.h"
#include "../src/flight_controller/fc_client.h"
#include "../src/hw/m01.h"
#include <csignal>
#include <cstdio>
#include "../src/record/record_io.h"
#include "../src/record/record_ipc.h"
#include <cstdlib>
#include <cstring>
#include <unistd.h>

static volatile sig_atomic_t stopping; ///< Запрос штатного завершения стенда.

/** @brief Выводит главный цикл из ожидания. @param[in] sig Номер сигнала. */
static void stop(int sig) { (void)sig; stopping = 1; }

/** @brief Запускает боевой координатор на двух PTY, используя отдельную блокировку стенда.
 * @param[in] argc Число аргументов. @param[in] argv Штатные аргументы -rec и каталог.
 * @return 0 после SIGTERM, 1 при ошибке старта.
 */
int main(int argc, char **argv)
{
    // Автозапуск передаёт сохранённую копию vo.cfg перед флагом записи.
    if (argc == 4 && !strcmp(argv[2], "-rec")) { ++argv; --argc; }
    if (argc != 3 || strcmp(argv[1], "-rec")) return 1;
    signal(SIGTERM, stop);
    signal(SIGINT, stop);
    VoSession session;
    if (!session.acquire(getenv("PROBE_LOCK"), argv[2])) return 1;
    if (getenv("PROBE_IPC") && *argv[2]) {
        if (record_start_mode(argv[2], 5000, 5000) ||
            (getenv("PROBE_BIN") && record_binary_start()) || record_links_start(argv[2])) return 1;
    }
    if (!session.start_sensors(getenv("PROBE_RANGE"), getenv("PROBE_ENDPOINT"),
                               getenv("PROBE_FC"), 115200, 1, 1)) return 1;
    bool reported = false;
    while (!stopping) {
        MavState fc{};
        M01History range{};
        fc_latest(&fc);
        m01_frame_history(1e100, &range);
        if (!reported && range.count && range.samples[range.count-1].mm == 4200 && fc.fix == 3) {
            puts("both sensors received");
            fflush(stdout);
            reported = true;
        }
        usleep(10000);
    }
    session.stop_sensors();
    return record_finish() ? 1 : 0;
}
