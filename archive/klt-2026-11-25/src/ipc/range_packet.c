/** @file range_packet.c
 * @brief Сериализация событий дальномера для AF_UNIX/SOCK_DGRAM.
 */
#include "range_packet.h"
#include <string.h>

/** @brief Записывает целое старшим байтом вперёд.
 * @param[out] dst Буфер из n байтов. @param[in] n Ширина поля. @param[in] value Значение.
 */
static void put_be(uint8_t *dst, unsigned n, uint64_t value)
{
    while (n) {
        dst[--n] = (uint8_t)value;
        value >>= 8;
    }
}

void range_packet_encode(uint8_t out[RANGE_PACKET_SIZE], unsigned kind, uint64_t session,
                         uint64_t seq, uint64_t ns, int mm, const char *result)
{
    memset(out, 0, RANGE_PACKET_SIZE);
    out[0] = 'R';
    out[1] = 'F';
    out[2] = 1;
    out[3] = (uint8_t)kind;
    put_be(out + 4, 8, session);
    put_be(out + 12, 8, seq);
    put_be(out + 20, 8, ns);
    put_be(out + 28, 4, (uint32_t)mm);
    size_t len = strlen(result);
    memcpy(out + 32, result, len < 16 ? len : 15);
}

/** @brief Читает без выравнивания. @param[in] b Байты. @param[in] n Ширина. @return Значение. */
static uint64_t get_be(const uint8_t *b, unsigned n)
{
    uint64_t value = 0;
    while (n--) value = (value << 8) | *b++;
    return value;
}

int range_packet_decode(const uint8_t *buf, unsigned size, RangePacket *p)
{
    if (size != RANGE_PACKET_SIZE || buf[0] != 'R' || buf[1] != 'F' || buf[2] != 1 ||
        buf[3] < 1 || buf[3] > 3 || !memchr(buf + 32, 0, 16)) return 0;
    p->kind = buf[3];
    p->session = get_be(buf + 4, 8);
    p->seq = get_be(buf + 12, 8);
    p->ns = get_be(buf + 20, 8);
    p->mm = (int32_t)get_be(buf + 28, 4);
    memcpy(p->result, buf + 32, 16);
    return p->session && p->seq && p->ns >= p->session;
}
