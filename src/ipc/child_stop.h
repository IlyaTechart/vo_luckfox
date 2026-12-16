/** @file child_stop.h
 * @brief Ограниченное ожидание поставщика UART в его единственном потоке-владельце. */
#pragma once
#include <errno.h>
#include <signal.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

/** @brief Дождаться выхода без блокирующего waitpid.
 * @param pid Свой дочерний процесс. @param ticks Число интервалов по 10 мс.
 * @return 1 после выхода, 0 при таймауте, -1 при ошибке. */
static inline int child_wait(pid_t pid, unsigned ticks)
{
    for (;;) {
        pid_t rc = waitpid(pid, NULL, WNOHANG);
        if (rc == pid || (rc < 0 && errno == ECHILD)) return 1;
        if (rc < 0 && errno != EINTR) return -1;
        if (!ticks--) return 0;
        const struct timespec delay = {0, 10000000};
        nanosleep(&delay, NULL);
    }
}

/** @brief Остановить службу, оставив время на сброс журналов.
 * @param pid PID без других потоков ожидания. @param grace Интервалы по 10 мс на SIGTERM.
 * @return 0 при штатном выходе, 1 после SIGKILL, -1 если процесс не удалось забрать. */
static inline int child_stop(pid_t pid, unsigned grace)
{
    if (pid <= 0) { errno = EINVAL; return -1; }
    int done = child_wait(pid, 0);
    if (done) return done > 0 ? 0 : -1;
    if (kill(pid, SIGTERM) && errno != ESRCH) return -1;
    done = child_wait(pid, grace);
    if (done) return done > 0 ? 0 : -1;
    if (kill(pid, SIGKILL) && errno != ESRCH) return -1;
    // Даже SIGKILL не снимает немедленно непрерываемое ожидание внутри ядра.
    done = child_wait(pid, 50);
    if (!done) errno = ETIMEDOUT;
    return done > 0 ? 1 : -1;
}
