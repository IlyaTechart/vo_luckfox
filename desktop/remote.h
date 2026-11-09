/**
 * @file remote.h
 * @brief Стенд «ноутбук рисует — плата считает»: обмен по TCP (по USB-сети) кадрами и результатами трекера.
 *
 * Ноутбук (vo_desktop --board АДРЕС) рисует синтетический пролёт (или читает видео) и на каждый кадр шлёт
 * плате сообщение «кадр»: заголовок (время, углы IMU, фокус) + серый кадр w×h без сжатия. Плата
 * (vo_synth --listen ПОРТ) кладёт кадр прямо в ячейку RVE, считает одометрию и отвечает сообщением
 * «результат»: состояние трекера + точки с хвостами (для рисования). Следующий кадр отправляется после
 * ответа — прогон повторяем, кадры не теряются.
 *
 * Обе стороны — little-endian, но размеры типов разные (указатели 4 и 8 байт, выравнивание double), поэтому
 * по сети идут только «упакованные» структуры из чисел фиксированного размера, без указателей.
 */
#ifndef REMOTE_H
#define REMOTE_H
#include <stdint.h>
#include <vector>
#include <opencv2/core.hpp>
#include "tracker.h"

#define REMOTE_PORT 9000    ///< TCP-порт платы (5555 занят adbd)
#define REMOTE_FRAME_MAGIC 0x31464f56u  ///< 'VOF1' — начало сообщения «кадр»

#define REMOTE_CONFIG_MAGIC 0x31434f56u ///< 'VOC1' — сообщение «настройки» (первое после подключения)

/**
 * @brief Настройки трекера и поиска точек (ноутбук → плата, один раз в начале): плата берёт их отсюда,
 *        поэтому ей не нужны ключи — всё задаётся на ноутбуке (ключами или vo_desktop.cfg).
 */
struct __attribute__((packed)) RemoteConfig {
    uint32_t magic;                                     ///< REMOTE_CONFIG_MAGIC
    int32_t  detect_w;                                  ///< FeatureParams
    float    quality, cell_quality, min_eig, edge_ratio;
    float    rot_max_deg, shift_frac;                   ///< TrackerParams
    int32_t  min_keep, shift_only_guess, fill_async, auto_tune;
    int32_t  rve_min_eig;                               ///< порог «цепкости» RVE (u0q8MinEigThr)
};

/**
 * @brief Заголовок кадра (ноутбук → плата); за ним — w·h байт серого кадра (если end == 0).
 */
struct __attribute__((packed)) RemoteFrame {
    uint32_t magic;     ///< 'VOF1'
    int32_t  w, h;      ///< размер кадра
    int32_t  end;       ///< 1 — кадров больше не будет (плата завершает работу)
    double   t;         ///< время кадра, с
    float    focal;     ///< фокусное расстояние, пикселей кадра (для учёта наклонов по IMU; 0 — нет)
    int32_t  imu_valid; ///< 1 — углы IMU есть
    float    roll, pitch, yaw;  ///< углы IMU, радианы
};

/**
 * @brief Подключиться к плате (ноутбук).
 * @param host адрес платы, например "172.32.0.93"
 * @param port порт
 * @return сокет или -1
 */
int remote_connect(const char *host, int port);

/**
 * @brief Ждать подключения ноутбука (плата).
 * @param port порт
 * @return сокет соединения или -1
 */
int remote_accept(int port);

/**
 * @brief Принять ровно n байт.
 * @return 0 — приняты, -1 — соединение закрыто или ошибка
 */
int remote_recv(int fd, void *buf, size_t n);

/**
 * @brief Отправить ровно n байт.
 * @return 0 — отправлены, -1 — ошибка
 */
int remote_send(int fd, const void *buf, size_t n);

/**
 * @brief Отправить результат трекера (плата): состояние, полное время обработки кадра на плате и точки.
 * @param fd       сокет
 * @param s        состояние трекера
 * @param ms_total время tracker_update на плате, мс
 * @param pts      точки для рисования
 * @return 0 — успех, -1 — ошибка
 */
int remote_send_result(int fd, const TrackerState &s, float ms_total, const std::vector<TrackerDrawPoint> &pts);

/**
 * @brief Принять результат трекера (ноутбук).
 * @param fd            сокет
 * @param[out] s        состояние трекера (ref_why и tune указывают на внутренние буферы модуля)
 * @param[out] ms_total время tracker_update на плате, мс
 * @param[out] pts      точки для рисования
 * @return 0 — успех, -1 — ошибка
 */
int remote_recv_result(int fd, TrackerState &s, float &ms_total, std::vector<TrackerDrawPoint> &pts);

#endif
