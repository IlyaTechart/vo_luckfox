/** @file odometry.h
 * @brief Выдача координат орто-ФК для MAVLink. Проверка через ctest -R mav_sync. */
#pragma once
#include "../ipc/odometry_packet.h"
#include "../vo/metric_track.h"

struct MavState;

/** @brief Связать угол трека с телеметрией той же экспозиции.
 * @param mav Выборка на время кадра. @param t Экспозиция по часам Zero, с.
 * @param psi Текущий курс трекера, рад. @param rotation Поправка направления шага, рад.
 * @return Поза FLU или пустая поза при ненадёжной привязке. */
MetricPose odometry_pose(const MavState &mav,double t,double psi,double rotation);

/** @brief Короткая история измеренных точек без предсказаний. */
struct OdometryState {
    struct Fix {
        double t, x, y, z; ///< Экспозиция, с, и координаты в LOCAL_FRD, м.
    } fixes[8]; ///< Последние точки для оценки скорости.
    unsigned count, epoch; ///< Размер истории и поколение часов контроллера.
    uint64_t session; ///< Сеанс дальномера.
    uint8_t reset; ///< Счётчик сбросов.
    bool initialized; ///< Уже известна первая система координат.
};

/** @brief Перевести результат на время экспозиции в LOCAL_FRD и BODY_FRD.
 * @param[in,out] s История канала. @param[in] r Завершённое решение MetricTrack.
 * @param[out] out Пакет при успехе. @return Есть непрерывная пара измерений. */
bool odometry_step(OdometryState &s,const MetricResult &r,OdometryPacket &out);
