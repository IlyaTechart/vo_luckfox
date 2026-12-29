/** @file odometry_packet.h
 * @brief Обратное направление сокета FC04. Поза на экспозиции или движение за интервал. */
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

constexpr uint32_t DELTA_VERSION=0x31445056; ///< Сигнатура VPD1. Старый получатель отвергает пакет по размеру.
constexpr uint32_t GROUND_VERSION=0x31475056; ///< VPG1. Отправка только после проверки стоянки владельцем UART.
constexpr uint32_t DISARMED_GROUND_VERSION=0x32475056; ///< VPG2. Стоянка с дрожанием картинки, только до арминга.
constexpr uint64_t DELTA_MAX_US=300000; ///< Длина одного подтверждённого интервала, мкс.

/** @brief Относительное движение в текущих осях корпуса, без координат старта. */
struct VisionDeltaPacket {
    uint64_t us; ///< Последняя экспозиция, CLOCK_MONOTONIC Zero, мкс.
    uint32_t version, epoch; ///< Формат и поколение часов ФК.
    uint64_t dt_us; ///< Действительное время между экспозициями, мкс.
    float angle[3]; ///< Вектор поворота от предыдущего положения корпуса, рад.
    float position[3]; ///< Приращение вперёд, вправо, вниз в конце интервала, м.
    float confidence; ///< Минимальный отклик ФК за интервал в шкале 0…100.
    uint32_t reserved; ///< Явное дополнение до границы 8 байт.
};
static_assert(sizeof(VisionDeltaPacket)==56,"VPD1");
