/**
 * @file mavlink_rx.h
 * @brief Приём данных полётного контроллера по UART (MAVLink v2, понимает и v1): крен, тангаж, курс, высота, GPS.
 *
 * Свой поток читает порт и разбирает пакеты (проверка контрольной суммы CRC-16/X.25 с «солью» CRC_EXTRA типа
 * сообщения). Берутся сообщения:
 *  - ATTITUDE (30)            — крен, тангаж, курс, рад;
 *  - GLOBAL_POSITION_INT (33) — широта/долгота, высота над морем и над точкой взлёта, курс, скорость;
 *  - VFR_HUD (74)             — высота, воздушная и путевая скорость, вертикальная скорость;
 *  - GPS_RAW_INT (24)         — «сырой» GPS: тип решения (fix), спутники;
 *  - SYSTEM_TIME (2)          — время UTC контроллера (у платы на поле без интернета часы неверные);
 *  - TIMESYNC (111)          — связь boot-часов контроллера и CLOCK_MONOTONIC камеры;
 *  - HEARTBEAT (0)            — номер системы контроллера (кому слать запросы).
 * Остальные пакеты пропускаются (но считаются). Контроллер просим присылать ATTITUDE 50 Гц, позицию и VFR_HUD 10 Гц
 * (COMMAND_LONG / MAV_CMD_SET_MESSAGE_INTERVAL; ArduPilot и PX4 понимают, остальные шлют как настроены).
 * Порт — без кода Rockchip, поэтому модуль собирается и на ПК (утилита tools/mav_test для проверки).
 */
#pragma once
#include <stdio.h>
#include <stdint.h>

/**
 * @brief Последнее, что известно от полётного контроллера. t_* — время получения по CLOCK_MONOTONIC, с
 *        (те же часы, что метки кадров камеры), 0 — сообщения ещё не было.
 */
struct MavState {
    uint32_t att_boot_ms, pos_boot_ms, system_boot_ms; ///< исходные метки измерений контроллера
    uint64_t gps_time_us;   ///< исходная GPS_RAW_INT.time_usec (boot или UTC по определению MAVLink)
    int compid;            ///< компонент выбранного автопилота
    int sync_valid;        ///< 1 — свежая привязка именно к boot-часам контроллера
    double sync_offset;    ///< t_fc_boot = t_camera_monotonic + sync_offset, с
    double sync_rtt;       ///< RTT лучшего обмена, с; это не гарантия точности датчика
    unsigned sync_epoch;   ///< номер эпохи TIMESYNC после скачка часов
    double att_used_boot_s, pos_used_boot_s; ///< время использованной оценки (исходной или интерполированной)
    int att_alignment, pos_alignment; ///< 0 — последние без sync, 1 — удержание, 2 — интерполяция, 3 — нет данных
    double   t_att;         ///< когда пришло ATTITUDE
    float    roll, pitch, yaw;      ///< крен, тангаж, курс, рад (ATTITUDE)
    double   t_pos;         ///< когда пришло GLOBAL_POSITION_INT
    double   lat, lon;      ///< широта, долгота, градусы
    float    alt_msl;       ///< высота над морем, м
    float    alt_rel;       ///< высота над точкой взлёта (дома), м — для перевода пикселей в метры
    float    vn, ve, vd;    ///< скорость на север, восток, вниз, м/с
    double   t_hud;         ///< когда пришло VFR_HUD
    float    airspeed, groundspeed, hud_alt, climb;  ///< м/с, м/с, м, м/с
    double   t_gps;         ///< когда пришло GPS_RAW_INT
    int      fix, sats;     ///< тип решения GPS (3 — 3D) и число спутников
    uint64_t unix_us;       ///< время UTC контроллера, мкс (SYSTEM_TIME), 0 — нет
    int      sysid;         ///< номер системы контроллера (из HEARTBEAT), 0 — ещё не слышали
    unsigned n_msgs;        ///< сколько пакетов принято (с верной контрольной суммой)
    unsigned n_crc_err;     ///< сколько пакетов отброшено из-за контрольной суммы
    unsigned n_att;         ///< сколько ATTITUDE принято
    unsigned long long n_bytes;     ///< сколько байт пришло из порта (байты есть, пакетов нет — не та скорость)
};

/**
 * @brief Открыть порт и запустить поток приёма.
 * @param dev  устройство (например "/dev/ttyS3"); обычный файл или "-" (stdin) — читать как есть, для проверок
 * @param baud скорость, бод (57600, 115200, 230400, 460800, 921600, 1500000)
 * @return 0 — запущено, -1 — порт не открылся (программа может работать дальше без контроллера)
 */
int mav_open(const char *dev, int baud);

/**
 * @brief Писать каждое принятое нужное сообщение строкой в CSV (заголовок пишется сразу). NULL — не писать.
 * @param f открытый файл (закрывает вызывающий, после mav_close)
 */
void mav_set_log(FILE *f);

/**
 * @brief Знаки крена и тангажа: контроллер может стоять повёрнутым относительно камеры/самолёта, тогда его крен
 *        (или тангаж) идёт «в другую сторону». Знак применяется сразу при разборе ATTITUDE — значит, и в mav.csv,
 *        и в frames.csv, и на вкладке «Плата» всё уже исправлено. Звать до mav_open.
 * @param roll_sign  +1 / -1 (ключ vo -mav-roll-sign)
 * @param pitch_sign +1 / -1 (ключ vo -mav-pitch-sign)
 */
void mav_set_signs(int roll_sign, int pitch_sign);

/**
 * @brief Прочитать -mav-roll-sign / -mav-pitch-sign из файла настроек vo (для mav_test: показывать так же, как vo)
 *        и применить mav_set_signs. Нет файла или ключей — знаки +1.
 * @param cfg_path путь к vo.cfg (на плате /userdata/vo.cfg)
 */
void mav_signs_from_cfg(const char *cfg_path);

/**
 * @brief Снимок состояния (под защитой, можно звать из любого потока).
 * @param[out] out куда скопировать
 */
void mav_get(MavState *out);

/** @brief Показания для времени захвата кадра: интерполяция истории при TIMESYNC, иначе последние.
 * @param out снимок и качество совмещения @param capture_t CLOCK_MONOTONIC кадра, с.
 */
void mav_get_frame(MavState *out, double capture_t);

/**
 * @brief Разобрать порцию байт (поток приёма вызывает сам; для проверок можно звать напрямую без mav_open).
 * @param buf байты из порта
 * @param n   сколько
 */
void mav_feed(const uint8_t *buf, int n);

/**
 * @brief Остановить поток и закрыть порт. Дождаться, пока файл журнала больше не пишется.
 */
void mav_close(void);

#define MAV_LIVE_PATH "/tmp/mav_live.txt"   ///< последние показания для веб-интерфейса (в ОЗУ, не на флешке)

/**
 * @brief Записать последние показания одной строкой «ключ=значение» в файл — для веб-интерфейса (вкладка «Плата»).
 *        Пишется во временный файл и переименовывается: читатель никогда не увидит половину строки.
 *        Углы — в градусах; age_* — сколько секунд назад пришло сообщение (-1 — ещё не было); seq растёт
 *        с каждой записью (по нему видно, что писатель жив).
 * @param path куда (обычно MAV_LIVE_PATH)
 * @param who  кто пишет: "vo" или "mav_test"
 */
void mav_write_live(const char *path, const char *who);
