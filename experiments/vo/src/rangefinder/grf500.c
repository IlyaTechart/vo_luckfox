/** @file grf500.c
 * @brief Бинарный протокол LightWare GRF-500. Запуск через VO_RANGE_SENSOR=grf500 rangefinder.
 */
#include "grf500.h"
#include <errno.h>
#include <poll.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum {
    PRODUCT = 0,    ///< Имя модели, 16 байт.
    STREAM = 30,    ///< Тип потока, uint32.
    TARGETS = 45,   ///< Пять пар дальность/сила и температура.
    MULTI = 6,      ///< Автоматическая выдача TARGETS.
    MAX_FRAME = 50  ///< Заголовок, 44 байта данных, CRC.
};

/** @brief Контекст одного открытия порта. */
typedef struct {
    int fd;                              ///< Порт принадлежит range_service.
    void (*event)(void *, const RangeEvent *); ///< Получатель событий.
    RangeRawWriter raw;                  ///< Необязательная трассировка.
    void *ctx;                           ///< Контекст службы.
} GrfPort;

/** @brief Привязка ответа к часам VO. @return Монотонное время, нс. */
static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

/** @brief Проверка целостности пакета LightWare, CRC-16/XMODEM.
 * @param p Пакет от 0xAA. @param n Размер до CRC. @return Контрольная сумма.
 */
static uint16_t checksum(const uint8_t *p, size_t n)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)p[i] << 8;
        for (int k = 0; k < 8; ++k)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return crc;
}

/** @brief Читать поле без выравнивания на ARM.
 * @param p Четыре байта младшим вперёд. @return Беззнаковое значение.
 */
static uint32_t get32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}

/** @brief Запросить регистр или временно переключить выдачу. Команд сохранения нет.
 * @param s Порт. @param id Регистр. @param value Минус один для чтения, иначе номер потока.
 * @return 1 при полной отправке, 0 при ошибке.
 */
static int command(GrfPort *s, int id, int value)
{
    uint8_t b[10] = {0xaa, 0x40, 0, (uint8_t)id};
    size_t size = 6;
    if (value >= 0) {
        b[1] = 0x41;
        b[2] = 1;
        b[4] = (uint8_t)value;
        size = 10;
    }
    const uint16_t crc = checksum(b, size-2);
    b[size-2] = (uint8_t)crc;
    b[size-1] = (uint8_t)(crc >> 8);
    const uint64_t limit = now_ns() + 100000000;
    for (size_t pos = 0; pos < size;) {
        if (now_ns() >= limit) return 0;
        struct pollfd out = {s->fd, POLLOUT, 0};
        if (poll(&out, 1, 20) < 0 && errno != EINTR) return 0;
        if (out.revents & (POLLERR | POLLHUP | POLLNVAL)) return 0;
        if (!(out.revents & POLLOUT)) continue;
        ssize_t n = write(s->fd, b+pos, size-pos);
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (n <= 0) return 0;
        if (s->raw) s->raw(s->ctx, now_ns(), "TX", b+pos, (size_t)n);
        pos += (size_t)n;
    }
    s->event(s->ctx, &(RangeEvent){"TX",id == PRODUCT ? "grf500" : "grf_stream",now_ns(),-2,b,size});
    return 1;
}

int grf500_select(GrfEcho *history, const uint8_t *data, uint64_t ns)
{
    // Пороги проекта. В записи 021 слабые дальние эхо имели 21…35 дБ.
    const int min_db = 36, margin_db = 6;
    int peak = 0;
    for (int i = 0; i < 5; ++i) {
        const int32_t mm = (int32_t)get32(data + 8*i);
        const int32_t db = (int32_t)get32(data + 8*i + 4);
        // Сильный ответ в слепой зоне тоже не даёт выбрать слабый дальний блик.
        if (mm > 0 && mm <= 500000 && db > peak) peak = db;
    }
    const uint64_t age = ns - history->ns;
    const int recent = history->mm > 0 && ns >= history->ns && age <= 1500000000ULL;
    int best = -1, best_db = 0, best_delta = 0;
    for (int i = 0; i < 5; ++i) {
        const int32_t mm = (int32_t)get32(data + 8*i);
        const int32_t db = (int32_t)get32(data + 8*i + 4);
        if (mm < 200 || mm > 500000 || db < min_db || db < peak-margin_db) continue;
        const int delta = mm > history->mm ? mm-history->mm : history->mm-mm;
        // Запас 0,5 м и изменение длины луча до 20 м/с. Выброс не сдвигает опору.
        if (recent && delta > 500 + (int)(age/50000)) continue;
        if (best > 0 && recent && delta != best_delta) {
            if (delta > best_delta) continue;
        } else if (db < best_db || (db == best_db && mm >= best)) continue;
        best = mm;
        best_db = db;
        best_delta = delta;
    }
    if (best > 0) *history = (GrfEcho){ns,best};
    return best;
}

void grf500_run(int fd, int (*stopping)(void), void (*event)(void *, const RangeEvent *),
                RangeRawWriter raw, void *context)
{
    GrfPort port = {fd,event,raw,context};
    GrfEcho echo = {0};
    enum { IDENTIFY, READ_STREAM, START, RUN } state = IDENTIFY;
    uint8_t buf[256];
    size_t used = 0;
    int previous = -1;
    const uint64_t start = now_ns();
    uint64_t ready_ns = 0; ///< Прогрев после подтверждения потока, заново при открытии UART.
    uint64_t last = 0, deadline = start+600000000;
    int repeated = 0;
    if (!command(&port, PRODUCT, -1)) return;
    while (!stopping()) {
        // При холодном пуске первый пакет может уйти только на выбор UART или I2C.
        // Повторяем чтение модели в том же сеансе, до фиксации нуля высоты VO.
        if (state == IDENTIFY && !repeated && now_ns()-start >= 100000000) {
            if (!command(&port,PRODUCT,-1)) return;
            repeated = 1;
        }
        if (now_ns() >= deadline) {
            event(context, &(RangeEvent){"STATUS","timeout",now_ns(),-2,NULL,0});
            break;
        }
        struct pollfd in = {fd,POLLIN,0};
        if (poll(&in, 1, 50) < 0 && errno != EINTR) break;
        if (in.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        if (!(in.revents & POLLIN)) continue;
        if (now_ns()-last > 100000000) used = 0;
        ssize_t n = read(fd,buf+used,sizeof(buf)-used);
        if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        if (n <= 0) break;
        last = now_ns();
        if (raw) raw(context,last,"RX",buf+used,(size_t)n);
        used += (size_t)n;
        size_t pos = 0;
        while (pos < used) {
            const uint8_t *b = buf+pos;
            if (*b != 0xaa) { ++pos; continue; }
            if (used-pos < 3) break;
            const unsigned flags = b[1] | ((unsigned)b[2]<<8);
            const size_t len = (flags>>6)+5;
            if (len < 6 || len > MAX_FRAME || (flags & 0x3e)) { ++pos; continue; }
            if (used-pos < len) break;
            if (checksum(b,len-2) != (b[len-2] | (b[len-1]<<8))) {
                event(context,&(RangeEvent){"RX","checksum",now_ns(),-2,b,len});
                ++pos;
                continue;
            }
            pos += len;
            // До подтверждения модели не меняем настройки устройства на UART.
            if (state == IDENTIFY && b[3] == PRODUCT && len == 22) {
                if (memcmp(b+4,"GRF500",7)) {
                    event(context,&(RangeEvent){"RX","wrong_model",last,-2,b,len});
                    return;
                }
                event(context,&(RangeEvent){"RX","grf500",last,-2,b,len});
                if (!command(&port,STREAM,-1)) return;
                state = READ_STREAM;
            } else if (state == READ_STREAM && b[3] == STREAM && len == 10) {
                uint32_t mode = get32(b+4);
                if (mode != 0 && mode != 5 && mode != MULTI) return;
                previous = (int)mode;
                if (!command(&port,STREAM,MULTI)) goto done;
                state = START;
            } else if (state == START && b[3] == STREAM && len == 10 && get32(b+4) == MULTI) {
                event(context,&(RangeEvent){"RX","grf_stream",last,-2,b,len});
                state = RUN;
                ready_ns = last + 2000000000ULL;
                deadline = last + 2500000000ULL;
            } else if (state == RUN && b[3] == TARGETS && len == MAX_FRAME) {
                // Клиент заменяет отсчёты с одинаковой меткой. При двух пакетах в одном
                // read сохраняем и потерю отражения, и последующее восстановление.
                const uint64_t ns = now_ns();
                // Первые эхо сохраняем для разбора, но они не должны смещать опору селектора.
                const int mm = ns < ready_ns ? -1 : grf500_select(&echo,b+4,ns);
                const char *result = ns < ready_ns ? "warmup" : mm > 0 ? "ok" : "no_value";
                event(context,&(RangeEvent){"RX",result,ns,mm,b,len});
                deadline = last + 2500000000ULL;
            } else continue;
            if (state != RUN) deadline = last + 600000000;
        }
        memmove(buf,buf+pos,used-pos);
        used -= pos;
    }
done:
    if (previous >= 0 && previous != MULTI) command(&port,STREAM,previous);
}
