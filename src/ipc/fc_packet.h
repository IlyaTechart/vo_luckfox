/** @file fc_packet.h
 * @brief Локальный протокол FC04 для одного Linux-хоста (ARM EABI или x86-64, little-endian).
 * Один SOCK_SEQPACKET передаёт один полный снимок. Метки UART в CLOCK_MONOTONIC, с.
 */
#pragma once
#include <stdint.h>
#include <limits>
#include <stddef.h>

/** @brief Измерения и счётчики на момент публикации. Нулевая метка означает отсутствие сообщения. */
struct FcTelemetry {
    uint64_t gps_time_us;   ///< исходная GPS_RAW_INT.time_usec (boot или UTC по определению MAVLink)
    double sync_offset;    ///< t_fc_boot = t_camera_monotonic + sync_offset, с
    double sync_rtt;       ///< RTT лучшего обмена, с; это не гарантия точности датчика
    double   t_att;         ///< когда пришло ATTITUDE
    double   t_pos;         ///< когда пришло GLOBAL_POSITION_INT
    double   lat, lon;      ///< широта, долгота, градусы
    double   t_hud;         ///< когда пришло VFR_HUD
    double   t_gps;         ///< когда пришло GPS_RAW_INT
    uint64_t unix_us;       ///< время UTC контроллера, мкс (SYSTEM_TIME), 0 — нет
    unsigned long long n_bytes;     ///< сколько байт пришло из порта (байты есть, пакетов нет — не та скорость)
    float    roll, pitch, yaw;      ///< крен, тангаж, курс, рад (ATTITUDE)
    float    alt_msl;       ///< высота над морем, м
    float    alt_rel;       ///< высота над точкой взлёта (дома), м — для перевода пикселей в метры
    float    vn, ve, vd;    ///< скорость на север, восток, вниз, м/с
    float    airspeed, groundspeed, hud_alt, climb;  ///< м/с, м/с, м, м/с
    uint32_t att_boot_ms, pos_boot_ms, system_boot_ms; ///< исходные метки измерений контроллера
    int compid;            ///< компонент выбранного автопилота
    int sync_valid;        ///< 1 — свежая привязка именно к boot-часам контроллера
    unsigned sync_epoch;   ///< номер эпохи TIMESYNC после скачка часов
    int      fix, sats;     ///< тип решения GPS (3 — 3D) и число спутников
    int      sysid;         ///< номер системы контроллера (из HEARTBEAT), 0 — ещё не слышали
    unsigned n_msgs;        ///< сколько пакетов принято (с верной контрольной суммой)
    unsigned n_crc_err;     ///< сколько пакетов отброшено из-за контрольной суммы
    unsigned n_att;         ///< сколько ATTITUDE принято
    double t_imu; ///< Время приёма SCALED_IMU на плате, с.
    uint32_t imu_ms; ///< Время измерения после загрузки ФК, мс.
    float acc[3], gyro[3]; ///< Удельная сила (м/с²) и угловая скорость (рад/с), оси FRD.
    uint16_t ekf_flags; ///< Флаги EKF_STATUS_REPORT от выбранного автопилота.
    double t_ekf; ///< Время приёма статуса фильтра на Zero, с.
    double t_baro; ///< Время приёма SCALED_PRESSURE на Zero, с.
    uint32_t baro_ms; ///< Метка давления по часам ФК, мс.
    float pressure_hpa; ///< Абсолютное давление первого барометра, гПа.
};

/** @brief Заголовок FC04, номер публикации и полный снимок. Счётчик начинается с 1 на новом соединении. */
struct FcPacket {
    uint32_t version; ///< Байты ASCII FC04.
    uint32_t sequence; ///< Растёт также при переполнении очереди сокета.
    double published; ///< CLOCK_MONOTONIC, с.
    FcTelemetry data; ///< Данные одного владельца UART.
};
constexpr int FC_CHANNEL = 3; ///< Номер унаследованного сокета в процессе flight_controller.
constexpr uint32_t FC_VERSION = 0x34304346; ///< FC04 включает барометр.
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && sizeof(int)==4 && sizeof(unsigned)==4 &&
              sizeof(float)==4 && sizeof(double)==8 && std::numeric_limits<float>::is_iec559 &&
              std::numeric_limits<double>::is_iec559, "FC04 scalar ABI");
static_assert(offsetof(FcTelemetry,roll)==88 && offsetof(FcTelemetry,att_boot_ms)==136 &&
              offsetof(FcTelemetry,t_ekf)==224 && offsetof(FcPacket,data)==16 &&
              offsetof(FcTelemetry,t_baro)==232 && sizeof(FcPacket)==264, "FC04 layout");
