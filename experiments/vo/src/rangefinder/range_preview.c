/** @file range_preview.c
 * @brief Публикация снимка UART для вкладки «Плата» владельцем порта.
 */
#include "range_preview.h"
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static const char live[] = "/tmp/m01_live"; ///< Снимок в tmpfs для вкладки «Плата».

/** @brief Время с загрузки платы, совместимое с /proc/uptime. @return Секунды. */
static double boot_time(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/** @brief Атомарно публикует один ответ, включая случай отсутствия отражения.
 * @param[in] stamp Время приёма на плате. @param[in] mm Дальность в мм или -1 без отражения.
 */
static void publish_live(double stamp, int mm)
{
    FILE *out = fopen("/tmp/m01_live.new", "w");
    if (!out) return;
    int ok = fprintf(out, "%.3f %d\n", stamp, mm);
    if (fclose(out) == 0 && ok > 0) rename("/tmp/m01_live.new", live);
}

/** @brief Ограниченный журнал одного владельца UART, время от загрузки в секундах. */
typedef struct {
    char tx[224];       ///< Последняя переданная команда сохраняется при непрерывном RX.
    char rx[12][224];   ///< Последние ответы в порядке приёма.
    unsigned next;      ///< Индекс следующей записи RX.
} M01Trace;

/** @brief Публикует снимок журнала в tmpfs после передачи команды или разбора ответа.
 * @param[in,out] trace Журнал потока UART. @param[in] tx Признак передачи.
 * @param[in] bytes Байты пакета. @param[in] len Длина пакета (до 50 байт).
 * @param[in] result Результат разбора. @param[in] mm Декодированная дальность или -1.
 */
static void trace_packet(M01Trace *trace, int tx, const uint8_t *bytes, size_t len,
                         const char *result, int mm)
{
    char *line = tx ? trace->tx : trace->rx[trace->next];
    if (!tx) trace->next = (trace->next + 1) % 12;
    const size_t cap = sizeof(trace->tx);
    int used = snprintf(line, cap, "%.3f %s %s %d", boot_time(), tx ? "TX" : "RX", result, mm);
    for (size_t i = 0; i < len && used >= 0 && (size_t)used + 3 < cap; ++i)
        used += snprintf(line + used, cap - used, " %02X", bytes[i]);
    FILE *out = fopen("/tmp/m01_trace.new", "w");
    if (!out) return;
    if (*trace->tx) fprintf(out, "%s\n", trace->tx);
    for (unsigned i = 0; i < 12; ++i) {
        const char *row = trace->rx[(trace->next + i) % 12];
        if (*row) fprintf(out, "%s\n", row);
    }
    if (fclose(out) == 0) rename("/tmp/m01_trace.new", "/tmp/m01_trace");
}

void range_preview(const RangeEvent *e)
{
    static M01Trace trace;
    if (e->length) {
        int tx = !strcmp(e->kind, "TX");
        trace_packet(&trace, tx, e->bytes, e->length, e->result, e->mm);
        if (!tx && e->mm != -2) publish_live(boot_time(), e->mm);
    } else if (!strcmp(e->result, "closed") || !strcmp(e->result, "opened")) {
        unlink(live);
        unlink("/tmp/m01_trace");
        memset(&trace, 0, sizeof(trace));
    }
}
