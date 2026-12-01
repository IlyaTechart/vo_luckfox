/** @file range_addr.h
 * @brief Адрес датаграмм Linux; @ в начале обозначает абстрактный сокет ядра.
 */
#pragma once
#include <stddef.h>
#include <string.h>
#include <sys/un.h>
#include <sys/socket.h>

#define RANGE_SOCKET "@vo.jc02.range.v1" ///< Единственный получатель VO на плате.

/** @brief Готовит адрес; файловые сокеты поддерживаются для стенда.
 * @param[out] addr Адрес. @param[in] name Имя сокета.
 * @return Длина либо 0 для некорректного имени.
 */
static inline socklen_t range_address(struct sockaddr_un *addr, const char *name)
{
    size_t n = strlen(name);
    if (!n || n >= sizeof(addr->sun_path)) return 0;
    memset(addr, 0, sizeof(*addr));
    addr->sun_family = AF_UNIX;
    memcpy(addr->sun_path, name, n);
    if (name[0] == '@') addr->sun_path[0] = 0;
    return (socklen_t)(offsetof(struct sockaddr_un, sun_path) + n + (name[0] != '@'));
}
