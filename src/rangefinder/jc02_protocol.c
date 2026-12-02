/** @file jc02_protocol.c
 * @brief Распознавание ответов JC02-1 и проверка контрольной суммы.
 */
#include "jc02_protocol.h"

size_t jc02_parse(const uint8_t *b, size_t n, int *mm, const char **result, size_t *length)
{
    *result = NULL;
    *length = 0;
    *mm = -2;
    if (b[0] != 0xAE) return 1;
    if (n < 2) return 0;
    if (b[1] != 0xA7) return 1;
    if (n < 3) return 0;
    if (b[2] != 4 && b[2] != 0x17) return 1;
    size_t len = b[2] + 4u;
    if (n < len) return 0;
    *length = len;
    if (b[len - 2] != 0xBC || b[len - 1] != 0xBE) {
        *result = "footer";
        return 1;
    }
    uint8_t sum = 0;
    for (size_t i = 2; i < len - 3; ++i) sum += b[i];
    if (sum != b[len - 3]) {
        *result = "checksum";
        return 1;
    }
    *result = "other";
    if (b[3] != 0) return len;
    if (len == 8) {
        if (b[4] == 0x8B) *result = "reset_ack";
        if (b[4] == 0x8E || b[4] == 0x0E) {
            *result = b[4] == 0x8E ? "ack" : "no_value";
            *mm = -1;
        }
        return len;
    }
    if (b[4] != 0x85) return len;
    /* MMSG: прямая дальность в байтах 3–4, единица в байте 19. */
    unsigned raw = ((unsigned)b[7] << 8) | b[8];
    *mm = -1;
    if (b[23] != 1) {
        *result = "unit";
    } else if (!raw || raw > INT16_MAX) {
        *result = "no_value";
    } else {
        *mm = (int)raw * 100;
        *result = "ok";
    }
    return len;
}
