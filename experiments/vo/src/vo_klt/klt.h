/** @file klt.h
 * @brief Параметры опорного кадра и соединение трекера с RVE. */
#pragma once
#include "lens.h"
struct RveLk;
struct KltParams {
    KltLens lens; ///< Профиль установленной камеры при 1920×1080.
    float rot_max_deg = 1.5f; ///< Предельный поворот от опоры, градусы.
    int min_keep = 50;        ///< Минимальное число согласных точек.
    float shift_frac = .25f;  ///< Предельный сдвиг в долях ширины.
    int shift_only_guess = 0; ///< Подсказывать процессорному KLT только перенос.
    int fill_async = 1;       ///< Искать точки в фоне.
    int auto_tune = 0;        ///< Подстраивать пороги по числу точек.
    bool dual_ref = false;    ///< Проверять резервную опору после серии потерь.
    int heading_imu = 0;      ///< Брать курс пути из IMU.
};
/** @return Параметры процесса, доступны для изменения до первого кадра. */
KltParams *klt_params();
/** @brief Подключить рабочие ячейки. @param full Полный кадр. @param coarse Малая копия. */
void tracker_use_rve(RveLk *full, RveLk *coarse);
/** @return Номер свободной для записи ячейки полного кадра. */
int tracker_next_slot();
/** @brief Дождаться фоновых читателей перед освобождением буферов. */
void tracker_stop_fill();
