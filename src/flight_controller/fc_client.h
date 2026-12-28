/** @file fc_client.h
 * @brief Клиент контроллера для vo. UART и журналы принадлежат процессу flight_controller.
 */
#pragma once
#include "../ipc/fc_packet.h"
#include "../ipc/odometry_packet.h"

/** @brief Передать одно измерение владельцу UART без ожидания.
 * @param packet Данные VO. @return true, если пакет помещён в сокет. */
bool fc_send_odometry(const OdometryPacket &packet);
/** @brief Передать неперекрывающийся интервал движения в корпусе.
 * @param packet Приращения. @return Пакет помещён в сокет. */
bool fc_send_delta(const VisionDeltaPacket &packet);

/** @brief Снимок контроллера с признаками совмещения по времени кадра. */
struct MavState : FcTelemetry {
    double att_used_boot_s, pos_used_boot_s; ///< время использованной оценки (исходной или интерполированной)
    int att_alignment, pos_alignment; ///< 0 — последние без sync, 1 — удержание, 2 — интерполяция, 3 — нет данных
    double baro_height_m, baro_used_boot_s; ///< Сглаженная баровысота на кадр, м, и время по часам ФК, с.
    unsigned baro_series; ///< Непрерывная серия давления, 0 при отсутствии опоры на кадр.
};

/** @brief Запускает поток IPC и контролирует дочерний процесс до fc_stop().
 * @param[in] dev Путь к UART. @param[in] baud Скорость UART, бод.
 * @param[in] roll_sign Знак крена. @param[in] pitch_sign Знак тангажа.
 * @param[in] directory Каталог записи, пустая строка отключает журналы.
 * @param[in] session_fd Блокировка сеанса (fd ≥ 4) до fc_stop или -1 на отдельном стенде.
 * @return 0 при запуске клиента, -1 при ошибке.
 */
int fc_start(const char *dev,int baud,int roll_sign,int pitch_sign,const char *directory,int session_fd=-1);
/** @brief Копирует последнее состояние. @param[out] out Снимок, нули при потере процесса. */
void fc_latest(MavState *out);
/** @brief Подбирает измерения для кадра без ожидания контроллера.
 * @param[out] out Снимок и признаки совмещения. @param[in] capture_t CLOCK_MONOTONIC кадра, с.
 */
void fc_frame(MavState *out,double capture_t);
/** @brief Завершает клиента и ждёт закрытия журналов дочернего процесса. Повторный вызов безопасен. */
void fc_stop();

/** @brief Отсчёт IMU в осях корпуса вперёд, вправо, вниз. */
struct FcImuSample {
    uint32_t ms; ///< Время измерения по часам ФК, мс.
    float acc[3], gyro[3]; ///< м/с² и рад/с.
};
/** @brief Копирует последнюю опору до начала и все следующие измерения до конца.
 * @param epoch Эпоха ФК. @param begin Начало шага, мс. @param end Конец, мс.
 * @param out Буфер назначения. @param capacity Ёмкость. @return Число отсчётов или 0 при разрыве.
 */
int fc_imu_window(unsigned epoch,uint32_t begin,uint32_t end,FcImuSample *out,int capacity);
