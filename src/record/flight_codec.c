/** @file flight_codec.c
 * @brief Компактное хранение аргументов printf на RV1106. Включается через -rec-binary 1.
 */
#include "flight_codec.h"
#ifdef VO_RECORD_IO
#include "record_io.h"
#endif
#include <stdarg.h>
#include <string.h>
#include <errno.h>
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error Flight logs require little endian
#endif
_Static_assert(sizeof(float)==4 && sizeof(double)==8, "IEEE 754 sizes");
static int binary; ///< Устанавливается отдельно в процессе VO и в службах.

void flight_mode(int enable) { binary = enable; }
int flight_binary(void) { return binary; }

/** @brief Переменная длина целого, младшие семёрки идут первыми.
 * @param p Место для десяти байт. @param v Беззнаковое число. @return Первый свободный байт. */
static unsigned char *integer(unsigned char *p, uint64_t v)
{
    while (v >= 128) { *p++ = (unsigned char)(v | 128); v >>= 7; }
    *p++ = (unsigned char)v;
    return p;
}

/** @brief Числа с плавающей точкой храним в 32 битах только при точном обратном преобразовании.
 * @param dst Буфер. @param cap Размер. @param id Номер шаблона.
 * @param fmt Шаблон из таблицы. @param ap Значения. @return Размер либо -1. */
static int encode(char *dst, size_t cap, unsigned id, const char *fmt, va_list ap)
{
    if (!binary) return vsnprintf(dst, cap, fmt, ap);
    unsigned char *p = (unsigned char *)dst, *end = p + cap;
    if (cap < 2 || id >= FL_COUNT) return -1;
    *p++ = 255;
    *p++ = id;
    while ((fmt = strchr(fmt, '%'))) {
        if (fmt[1] == '%') { fmt += 2; continue; }
        if (end - p < 10) return -1;
        ++fmt;
        fmt += strspn(fmt, "+.0123456789");
        int wide = !strncmp(fmt, "ll", 2);
        if (wide) fmt += 2;
        int size = *fmt == 'z';
        if (size) ++fmt;
        switch (*fmt++) {
        case 'd': {
            int64_t v = wide ? va_arg(ap, long long) : va_arg(ap, int);
            p = integer(p, ((uint64_t)v << 1) ^ (uint64_t)-(v < 0));
            break;
        }
        case 'u':
            p = integer(p, wide ? va_arg(ap, unsigned long long) :
                        size ? va_arg(ap, size_t) : va_arg(ap, unsigned));
            break;
        case 'f': case 'g': {
            double v = va_arg(ap, double);
            float small = (float)v;
            if (v == (double)small) {
                *p++ = 4;
                memcpy(p, &small, 4); p += 4;
            } else {
                *p++ = 8;
                memcpy(p, &v, 8); p += 8;
            }
            break;
        }
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (!s) s = "(null)";
            size_t n = strlen(s) + 1;
            if (n > (size_t)(end-p)) return -1;
            memcpy(p, s, n); p += n;
            break;
        }
        default: return -1;
        }
    }
    return (int)(p - (unsigned char *)dst);
}

int flight_pack(char *dst, size_t cap, unsigned id, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = encode(dst, cap, id, fmt, ap);
    va_end(ap);
    return n;
}

int flight_emit(FILE *f, unsigned id, const char *fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = binary ? encode(buf, sizeof(buf), id, fmt, ap) : vfprintf(f, fmt, ap);
    va_end(ap);
    if (!binary) return n;
    if (n < 0) {
        // Маркер ошибки не позволяет принять следующую строку за продолжение испорченной.
        fputs("\377\376", f);
#ifdef VO_RECORD_IO
        record_fail(EOVERFLOW);
#endif
        errno = EOVERFLOW;
        return -1;
    }
    return fwrite(buf, 1, n, f) == (size_t)n ? n : -1;
}

void flight_hex(FILE *f, const uint8_t *data, size_t size)
{
    if (binary) {
        while (size) {
            size_t n = size > 65535 ? 65535 : size;
            unsigned char h[] = {255, 255, n & 255, n >> 8};
            fwrite(h, 1, sizeof(h), f);
            fwrite(data, 1, n, f);
            data += n;
            size -= n;
        }
    } else {
        for (size_t i = 0; i < size; ++i) fprintf(f, "%02X", data[i]);
    }
    fputc('\n', f);
}
