/**
 * @file mavlink_rx.h
 * @brief Приём данных полётного контроллера по UART (MAVLink v2, понимает и v1): крен, тангаж, курс, высота, GPS.
 *
 * Вызывающий поток читает порт и разбирает пакеты (проверка контрольной суммы CRC-16/X.25 с «солью» CRC_EXTRA типа
 * сообщения). Берутся сообщения:
 *  - ATTITUDE (30)            — крен, тангаж, курс, рад;
 *  - SCALED_PRESSURE (29)     — давление первого барометра, гПа, запрос 25 Гц в режиме приращений;
 *  - EKF_STATUS_REPORT (193)  — готовность оценки ориентации для привязки VO;
 *  - EXTENDED_SYS_STATE (245) — подтверждение стоянки перед отправкой нулевых приращений;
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

#include "../ipc/fc_packet.h"
#include "../ipc/odometry_packet.h"

/**
 * @brief Открыть порт и подготовить его к вызовам mav_poll.
 * @param dev  устройство (например "/dev/ttyS3"); обычный файл или "-" (stdin) — читать как есть, для проверок
 * @param baud скорость, бод (57600, 115200, 230400, 460800, 921600, 1500000)
 * @param[in] epoch Начальная эпоха времени при перезапуске процесса.
 * @return 0 — запущено, -1 — порт не открылся (программа может работать дальше без контроллера)
 */
int mav_open(const char *dev, int baud,unsigned epoch=0);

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
 * @brief Снимок состояния в потоке-владельце UART.
 * @param[out] out куда скопировать
 */
void mav_get(FcTelemetry *out);

/** @brief Обрабатывает доступные байты и обслуживает таймеры MAVLink в вызывающем потоке.
 * @param[in] timeout_ms Максимальное ожидание UART, мс.
 * @param[in] wake_fd Сокет входящих решений VO или -1. @return 0 при работе, -1 при потере порта.
 */
int mav_poll(int timeout_ms,int wake_fd=-1);

/** @brief Передать свежее измерение через уже открытый UART. Только поток mav_poll.
 * @param packet Измерение экспозиции и её эпоха. @return Принято к отправке. */
bool mav_send_odometry(const OdometryPacket &packet);
/** @brief Передать VISION_POSITION_DELTA через UART с теми же проверками времени.
 * @param packet Измерение в осях корпуса. @return Принято к отправке. */
bool mav_send_delta(const VisionDeltaPacket &packet);
/** @brief Вызывает функцию для каждого обработанного сообщения в потоке приёма.
 * @param[in] callback Получает снимок и монотонную метку; NULL отключает публикации.
 */
void mav_on_sample(void (*callback)(const FcTelemetry &,double));
/** @brief Записывает GPS_RAW_INT с fix >= 2 в отдельный трек.
 * @param[in] f Файл в режиме добавления, принадлежит вызывающему до mav_close().
 */
void mav_set_gps_log(FILE *f);

/**
 * @brief Разобрать порцию байт (поток приёма вызывает сам; для проверок можно звать напрямую без mav_open).
 * @param buf байты из порта
 * @param n   сколько
 */
void mav_feed(const uint8_t *buf, int n);

/**
 * @brief Сбросить журналы на диск и закрыть порт в потоке-владельце.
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

/** @brief Подключить журнал инерциальных измерений. @param f CSV или NULL. */
void mav_set_imu_log(FILE *f);
