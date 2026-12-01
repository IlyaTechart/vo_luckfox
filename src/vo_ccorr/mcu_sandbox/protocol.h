/** @file protocol.h
 * @brief Формат одного задания A7 → HP_MCU для проверки целочисленной карты. */
#pragma once
#include <stdint.h>

#define SRAM_ADDR 0xff6fe000u ///< Область 8 КиБ, штатно используемая загрузчиком Rockit.
#define SHARED_OFFSET 0x800u ///< После кода, до стека в конце SRAM.
#define MBOX_ADDR 0xff5c0000u ///< Обычный Mailbox из TRM, глава 27.
#define CHANNEL_BIT 2u ///< Канал 1. Стенд владеет MCU целиком.
enum { PING = 1, CORRELATE = 2 }; ///< Команды тестовой прошивки.

/** @brief Общая память, результат хранится по строкам карты 33×19. */
struct job {
    uint32_t ready; ///< Метка завершения старта.
    uint32_t cycles; ///< Такты между началом и концом вычисления на MCU.
    uint32_t timestamp; ///< Счётчик MCU для измерения частоты.
    uint8_t pattern[18][32]; ///< Центральный шаблон опорного кадра.
    uint8_t current[36][64]; ///< Текущий кадр.
    uint32_t scores[19][33]; ///< Суммы попарных произведений.
};
_Static_assert(SHARED_OFFSET + sizeof(struct job) <= 8192 - 512, "SRAM stack overlap");
