/**
 * @file snaplog.h
 * @brief Журнал снимков трекера `points.bin`: на каждый кадр — состояние трекера (как в отладочном видео),
 *        точки (положение, номер, найдена/согласна) и попал ли кадр в видео.
 *
 * Зачем: плата в полёте пишет СЫРОЕ видео (его можно прогонять на стенде), а отладочное видео «как в вебе»
 * (точки, хвосты, текст) собирает потом ПК программой `flight_render` — по этому журналу, тем же кодом
 * рисования (tracker_draw / tracker_text). Так видно, что плата реально делала в воздухе, и плата не тратит
 * время на рисование. Хвосты точек в файл не пишутся (дорого): ПК собирает их по номеру точки.
 *
 * Формат (little-endian, как у платы и ПК): заголовок SnapFileHdr, затем записи: SnapRec + n_pts × SnapPt.
 * Размер ~200 Б + 7 Б на точку на кадр: при 60 точках и 30 кадрах/с ≈ 20 КБ/с ≈ 70 МБ/ч.
 */
#ifndef SNAPLOG_H
#define SNAPLOG_H

#include <stdio.h>
#include <stdint.h>
#include <vector>
#include "tracker.h"

#define SNAP_MAGIC      0x31504E53u     ///< «SNP1» — начало файла
#define SNAP_REC_MAGIC  0x52504E53u     ///< «SNPR» — начало записи кадра (по нему видно, что файл не сбит)

/**
 * @brief Заголовок файла.
 */
struct __attribute__((packed)) SnapFileHdr {
    uint32_t magic;         ///< SNAP_MAGIC
    uint16_t version;       ///< 1 — KLT; 2 — добавлены метод и диагностика фазы.
    uint16_t frame_w;       ///< ширина кадра алгоритма, пикселей
    uint16_t frame_h;       ///< высота кадра алгоритма
    uint16_t reserved;      ///< 0
};

/**
 * @brief Дополнительно к трекеру — то, что знает vo_main: тайминги, метры трекера, контроллер.
 */
struct SnapExtra {
    float fps;              ///< последний измеренный fps
    float ms_prep;          ///< подготовка кадра (RGA), мс
    float ms_vo;            ///< весь алгоритм, мс
    float tk_x, tk_y;       ///< трекер в метрах: смещение от старта, м
    float tk_dist;          ///< пройденный путь, м
    float tk_h;             ///< высота, по которой считались метры, м
    float roll, pitch;      ///< крен, тангаж контроллера, градусы (NAN — нет данных)
    float alt_rel;          ///< высота контроллера над точкой включения, м (NAN — нет)
};

/**
 * @brief Запись кадра: номер, попал ли в видео, состояние трекера (как WireState стенда), SnapExtra.
 */
struct __attribute__((packed)) SnapRec {
    uint32_t magic;                 ///< SNAP_REC_MAGIC
    uint32_t frame;                 ///< номер кадра (тот же, что в frames.csv)
    uint8_t  rec;                   ///< 1 — кадр есть в видеозаписи (кодер мог пропустить кадр)
    uint16_t n_pts;                 ///< сколько точек следует за записью
    double   t;                     ///< время кадра, с (камера)
    int32_t  points, tracked, cells, ok, mode, added, refs, ref_age, coarse, imu, pred_run;
    int32_t  frames_ok, frames_pred, frames_lost, fdw, inliers;
    float    m_dx, m_dy, m_theta, m_rms;
    float    g_dx, g_dy, g_theta;
    double   X, Y, psi;
    float    vx, vy, vth, dt;
    float    ms_klt, ms_ransac, ms_fill, ms_fill_bg, ms_coarse, feig, noise;
    char     ref_why[12];           ///< причина последней смены опорного кадра
    char     tune[16];              ///< последнее действие автоподстройки
    float    fps, ms_prep, ms_vo;   ///< SnapExtra
    float    tk_x, tk_y, tk_dist, tk_h;
    float    roll, pitch, alt_rel;
};

/**
 * @brief Точка: положение ×8 (1/8 пикселя), номер, флаги.
 */
struct __attribute__((packed)) SnapPt {
    int16_t  x8, y8;        ///< положение на кадре × 8 (кадр 1920 → до 15360, влезает в int16)
    uint16_t id;            ///< номер точки (младшие 16 бит — для хвостов хватает)
    uint8_t  flags;         ///< бит 0 — найдена KLT, бит 1 — согласна с движением
};

// ---------------- Запись (плата) ----------------

/**
 * @brief Открыть файл журнала и записать заголовок.
 * @param path путь (обычно ПАПКА_ПОЛЁТА/points.bin)
 * @param w, h размер кадра алгоритма
 * @return 0 — успех, -1 — не открылся (vo пишет полёт дальше без журнала точек)
 */
int snaplog_open(const char *path, int w, int h);

/**
 * @brief Записать текущий снимок трекера (сам зовёт tracker_snapshot / tracker_get_snapshot).
 * @param frame номер кадра
 * @param rec   1 — кадр ушёл в видео
 * @param t     время кадра, с
 * @param ex    тайминги, метры, контроллер
 */
void snaplog_write(int frame, int rec, double t, const SnapExtra &ex);

/**
 * @brief Передать накопленные снимки писателю на плате или синхронизировать файл при прямой записи на ПК.
 */
void snaplog_sync(void);

/**
 * @brief Закрыть файл (со сбросом на диск).
 */
void snaplog_close(void);

// ---------------- Чтение (ПК, flight_render) ----------------

/**
 * @brief Кадр из журнала.
 */
struct SnapFrame {
    int frame;                              ///< номер кадра
    int rec;                                ///< 1 — кадр есть в видео
    double t;                               ///< время кадра, с
    TrackerState s;                         ///< состояние трекера (ref_why/tune — во внутренних буферах)
    SnapExtra ex;                           ///< тайминги, метры, контроллер
    std::vector<TrackerDrawPoint> pts;      ///< точки (хвосты пустые — их собирает читатель по id)
};

/**
 * @brief Открыть журнал и прочитать заголовок.
 * @param path путь к points.bin
 * @param[out] w, h размер кадра алгоритма
 * @return открытый файл или NULL (нет файла / чужой формат)
 */
FILE *snaplog_read_open(const char *path, int &w, int &h);

/**
 * @brief Прочитать следующую запись.
 * @param f открытый журнал
 * @param[out] out кадр
 * @return 1 — прочитана, 0 — конец файла (или оборванная последняя запись — после выдернутого питания)
 */
int snaplog_read(FILE *f, SnapFrame &out);

#endif
