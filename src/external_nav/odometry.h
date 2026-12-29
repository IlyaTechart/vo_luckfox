/** @file odometry.h
 * @brief Выдача координат орто-ФК для MAVLink. Проверка через ctest -R mav_sync. */
#pragma once
#include "../ipc/odometry_packet.h"
#include "../vo/metric_track.h"

struct MavState;

/** @brief Привязка локальных осей VO к курсу автопилота на начало сеанса. */
struct OdometryHeading {
    unsigned epoch=0; ///< Эпоха синхронизации с контроллером.
    double start=0, last=0; ///< Первая и последняя экспозиции устойчивого участка, с.
    double first_yaw=0, first_delta=0; ///< Курс и разность углов в начале участка, рад.
    double offset=NAN; ///< Постоянный поворот осей по часовой стрелке, рад. NAN до готовности.
};

/** @brief Связать угол трека с телеметрией той же экспозиции.
 * @param[in,out] heading Привязка ориентации с начала сеанса.
 * @param mav Выборка на время кадра. @param t Экспозиция по часам Zero, с.
 * @param psi Текущий курс трекера, рад. @param rotation Поправка направления шага, рад.
 * @return Поза FLU или пустая поза при ненадёжной привязке. */
MetricPose odometry_pose(OdometryHeading &heading,const MavState &mav,double t,double psi,double rotation);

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

/** @brief Незакрытый интервал между двумя сообщениями в осях корпуса. */
struct BodyDelta {
    MetricPose first{}, last{}; ///< Ориентации на границах интервала без привязки к северу.
    double first_height=NAN, last_height=NAN; ///< Сглаженная вертикальная дальность на границах, м.
    uint64_t session=0, begin=0, end=0; ///< Сеанс лазера и время экспозиций, мкс.
    double forward=0, right=0; ///< Сумма шагов в горизонтальных осях текущего корпуса, м.
    float confidence=100; ///< Худший отклик за интервал, проценты.
};

/** @brief Сохранить ориентацию и отклик кадра без привязки GPS.
 * @param mav Телеметрия на кадр. @param t Экспозиция, с. @param yaw Локальный угол шага, рад.
 * @param response Отклик ФК. @return Поза для последующей обработки или пустая при отказе. */
MetricPose body_pose(const MavState &mav,double t,double yaw,float response);

/** @brief Добавить один подтверждённый шаг или оборвать интервал при потере опоры.
 * @param[in,out] s Интервал выдачи. @param r Итог MetricTrack с позой экспозиции. */
void body_delta_add(BodyDelta &s,const MetricResult &r);

/** @brief Закрыть весь накопленный интервал один раз после обработки очереди лазера.
 * @param[in,out] s Интервал выдачи. @param[out] out Полный пакет.
 * @return Есть новое измерение с непрерывной историей. */
bool body_delta_take(BodyDelta &s,VisionDeltaPacket &out);

/** @brief Проверка покоя по кадрам и IMU при отсутствии метрического шага. */
struct GroundDelta {
    uint64_t since=0, begin=0, last=0; ///< Начало наблюдения, пакета и последняя экспозиция, мкс.
    unsigned epoch=0; ///< Эпоха часов на старте проверки.
    double x=0, y=0, x0=0, y0=0; ///< Последняя точка и начало окна, пиксели.
    double dx=0, dy=0, step=0; ///< Сглаженный вектор шага и средняя длина шага, пиксели.
    uint64_t quiet_since=0; ///< Начало спокойного участка IMU для проверки дрожания, мкс.
    uint64_t jitter=0; ///< Последний выход за обычные пороги картинки, мкс.
    float confidence=100; ///< Минимальный отклик за интервал, проценты.
};

/** @brief Выбрать обычное приращение или запрос на передачу нуля при подтверждённой стоянке.
 * @param[in,out] body Интервал измеренных шагов. @param[in,out] ground История покоя.
 * @param f Кадр камеры. @param mav Телеметрия кадра. @param[out] out Пакет для владельца UART.
 * @return Пакет готов к проверке и отправке. */
bool body_delta_frame(BodyDelta &body,GroundDelta &ground,const MetricFrame &f,
                      const MavState &mav,VisionDeltaPacket &out);
