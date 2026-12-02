/** @file range_reset.c
 * @brief Сброс JC02-1 через локальный сокет владельца UART, без второго открытия порта.
 */
#define _GNU_SOURCE
#include "range_reset.h"
#include "../ipc/range_addr.h"
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <unistd.h>

/** @brief Построить отдельный адрес для каждого UART, включая стендовые PTY.
 * @param device Путь tty. @param addr Получатель адреса. @return Длина или 0 при ошибке.
 */
static socklen_t address(const char *device, struct sockaddr_un *addr)
{
    char name[sizeof(addr->sun_path)];
    int n = snprintf(name, sizeof(name), "@vo.jc02.reset:%s", device);
    return n > 0 && (size_t)n < sizeof(name) ? range_address(addr, name) : 0;
}

int range_reset_listen(const char *device)
{
    struct sockaddr_un addr;
    socklen_t len = address(device, &addr);
    int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return -1;
    if (!len || bind(fd, (struct sockaddr *)&addr, len) || listen(fd, 1)) {
        close(fd);
        return -1;
    }
    return fd;
}

int range_reset_request(const char *device)
{
    struct sockaddr_un addr;
    socklen_t len = address(device, &addr);
    int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) return 1;
    int result = 1;
    if (connect(fd, (struct sockaddr *)&addr, len) < 0) {
        if (errno == ECONNREFUSED || errno == ENOENT) result = 2;
    } else {
        struct pollfd p = {fd, POLLIN, 0};
        char reply;
        if (poll(&p, 1, 3500) > 0 && recv(fd, &reply, 1, 0) == 1 && reply == 'K') result = 0;
    }
    close(fd);
    return result;
}
