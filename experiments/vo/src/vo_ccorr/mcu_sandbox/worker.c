/** @file worker.c
 * @brief Стендовая прошивка RV32IMC. После сброса опрашивает канал 1 Mailbox. */
#include "protocol.h"

/** @brief Получить младшие 32 бита аппаратного счётчика. @return Такты ядра. */
static inline uint32_t cycle(void)
{
    uint32_t value;
    __asm__ volatile("csrr %0, mcycle" : "=r"(value) :: "memory");
    return value;
}

/** @brief Обработать команды стенда. Исполняется с отключёнными IRQ и исходным режимом кэша. */
void worker(void)
{
    volatile uint32_t *box = (void *)MBOX_ADDR;
    struct job *j = (void *)(SRAM_ADDR + SHARED_OFFSET);
    uint32_t last = box[5];
    __asm__ volatile("fence iorw,iorw" ::: "memory");
    *(volatile uint32_t *)&j->ready = 0x56524d43;
    for (;;) {
        uint32_t seq = box[5];
        if (seq == last) continue;
        last = seq;
        __asm__ volatile("fence iorw,iorw" ::: "memory");
        uint32_t cmd = box[4];
        uint32_t start = cycle();
        if (cmd == CORRELATE) {
            for (int y = 0; y < 19; ++y)
                for (int x = 0; x < 33; ++x) {
                    uint32_t sum = 0;
                    for (int v = 0; v < 18; ++v)
                        for (int u = 0; u < 32; ++u)
                            sum += j->pattern[v][u] * j->current[y+v][x+u];
                    j->scores[y][x] = sum;
                }
        }
        j->timestamp = cycle();
        j->cycles = j->timestamp - start;
        __asm__ volatile("fence iorw,iorw" ::: "memory");
        box[14] = cmd;
        __asm__ volatile("fence iorw,iorw" ::: "memory");
        box[15] = seq;
    }
}
