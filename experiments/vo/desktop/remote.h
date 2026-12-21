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
#include <cmath>
#include <vector>
#include <opencv2/core.hpp>
#include "tracker.h"

#define REMOTE_PORT 9000    ///< TCP-порт платы (5555 занят adbd)
#define REMOTE_FRAME_MAGIC 0x32464f56u  ///< 'VOF2' — кадр с высотой.

#define REMOTE_CONFIG_TILT_MAGIC 0x33434f56u ///< 'VOC3' — после RemoteConfig передаётся float tilt_filter_ms.
#define REMOTE_CONFIG_MAGIC 0x32434f56u ///< 'VOC2' — настройки с выбором алгоритма.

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
    int32_t  realtime;      ///< 1 — «как камера»: плата моделирует камеру 30 к/с с очередью и пропусками кадров
    int32_t  cam_queue;     ///< сколько кадров камеры может ждать в очереди (буферы драйвера), обычно 4
    int32_t algorithm, phase_width, heading_imu; ///< Общие настройки VO.
    float height_threshold, phase_response, phase_overlap, phase_crop, phase_psr; ///< Пороги.
    float    prep_ms;       ///< время подготовки кадра в vo (RGA: кадр камеры → серый), добавляется к времени трекера
};

/**
 * @brief Заголовок кадра (ноутбук → плата); за ним — w·h байт серого кадра (если end == 0).
 */
struct __attribute__((packed)) RemoteFrame {
    uint32_t magic;     ///< REMOTE_FRAME_MAGIC
    int32_t  w, h;      ///< Размер серого кадра в пикселях, каждая сторона 32…4096, постоянен в пределах прогона.
    int32_t  end;       ///< 1 — кадров больше не будет (плата завершает работу)
    double   t;         ///< время кадра, с
    float    focal;     ///< фокусное расстояние, пикселей кадра (для учёта наклонов по IMU; 0 — нет)
    int32_t  imu_valid; ///< 1 — углы IMU есть
    float height;      ///< Высота над землёй, -1/NaN — неизвестна.
    float    roll, pitch, yaw;  ///< углы IMU, радианы
};

/** @brief Проверить параметры, которые vo_synth использует до первого кадра.
 * @param c Настройки. @param tilt_ms Окно сглаживания. @return true для допустимого пакета. */
inline bool remote_config_valid(const RemoteConfig &c, float tilt_ms)
{
    return (c.magic == REMOTE_CONFIG_MAGIC || c.magic == REMOTE_CONFIG_TILT_MAGIC) &&
           c.algorithm == VO_PHASE && c.phase_width >= 32 && c.phase_width <= 512 &&
           c.phase_response >= 0 && c.phase_response <= 1 &&
           c.phase_overlap >= 0 && c.phase_overlap <= 1 &&
           c.phase_crop >= 0 && c.phase_crop <= 1 &&
           std::isfinite(c.phase_psr) && c.phase_psr >= 0 &&
           std::isfinite(tilt_ms) && tilt_ms >= 0 &&
           (c.realtime == 0 || c.realtime == 1) &&
           (!c.realtime || (c.cam_queue >= 1 && c.cam_queue <= 64)) &&
           std::isfinite(c.prep_ms) && c.prep_ms >= 0;
}

/** @brief Проверить геометрию и измерения до выделения памяти.
 * @param h Заголовок. @param width Проверенная ширина ФК. @return true для рабочего кадра. */
inline bool remote_frame_valid(const RemoteFrame &h, int width)
{
    if (h.w < 32 || h.w > 4096 || h.h < 32 || h.h > 4096) return false;
    // Для очень узких кадров даже допустимая ширина даёт огромную высоту FFT.
    int rows = cvRound(h.h * double(width) / h.w);
    return rows >= 8 && rows <= 512 && std::isfinite(h.t * 1000.) &&
           std::isfinite(h.focal) && h.focal >= 0 && !std::isinf(h.height) &&
           (h.imu_valid == 0 || (h.imu_valid == 1 && std::isfinite(h.roll) &&
                                std::isfinite(h.pitch) && std::isfinite(h.yaw)));
}

/**
 * @brief Подключиться к плате (ноутбук).
 * @param host адрес платы, например "172.32.0.93"
 * @param port порт
 * @param quiet 1 — не печатать ошибку (когда будет ещё попытка)
 * @return сокет или -1
 */
int remote_connect(const char *host, int port, int quiet = 0);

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
 * @param dropped  1 — режим «как камера»: кадр пропущен (очередь камеры была полна), трекер его не видел
 * @param latency_ms задержка: от съёмки кадра до начала его обработки, мс (режим «как камера»)
 * @return 0 — успех, -1 — ошибка
 */
int remote_send_result(int fd, const TrackerState &s, float ms_total, const std::vector<TrackerDrawPoint> &pts,
                       int dropped = 0, float latency_ms = 0);

/**
 * @brief Принять результат трекера (ноутбук).
 * @param fd            сокет
 * @param[out] s        состояние трекера (ref_why и tune указывают на внутренние буферы модуля)
 * @param[out] ms_total время tracker_update на плате, мс
 * @param[out] pts      точки для рисования
 * @param[out] dropped  если не NULL: 1 — кадр пропущен (тогда s и pts не меняются)
 * @param[out] latency_ms если не NULL: задержка кадра, мс
 * @return 0 — успех, -1 — ошибка
 */
int remote_recv_result(int fd, TrackerState &s, float &ms_total, std::vector<TrackerDrawPoint> &pts,
                       int *dropped = NULL, float *latency_ms = NULL);

#endif
