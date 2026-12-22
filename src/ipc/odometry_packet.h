/** @file odometry_packet.h
 * @brief Обратное направление сокета FC02. Одна экспозиция на одно сообщение. */
#pragma once
#include <stdint.h>

constexpr uint32_t ODOM_VERSION=0x314D444F; ///< Сигнатура ODM1 внутри одного хоста.
constexpr uint64_t ODOM_MAX_US=250000; ///< Предельный возраст на выходе UART, мкс.

/** @brief Измерение VO в локальной системе с началом в точке старта. */
struct OdometryPacket {
    uint64_t us; ///< Экспозиция по CLOCK_MONOTONIC Zero, мкс.
    uint32_t version, epoch; ///< Формат сообщения и эпоха TIMESYNC.
    float xyz[3]; ///< Вперёд при старте, вправо при старте, вниз, м.
    float q[4]; ///< Единичный кватернион корпус → локальная система, wxyz.
    float velocity[3]; ///< Скорость в текущих осях корпуса FRD, м/с.
    uint8_t reset; ///< Смена начала отсчёта.
    uint8_t reserved[7]; ///< Нулевое дополнение.
};
static_assert(sizeof(OdometryPacket)==64,"ODM1");
