/** @file metric_track.h
 * @brief Пересчёт покадровых смещений в метры с ограниченным ожиданием JC02-1.
 */
#pragma once
#include "../hw/m01_scale.h"
#include "track_mode.h"
#include "phase_position.h"
#include <cmath>
#include <deque>

/** @brief Ориентация для фильтра в локальной системе метрического трека. */
struct MetricPose {
    uint32_t ms=0, att_ms=0; ///< Экспозиция и последнее измерение углов по часам ФК, мс.
    unsigned epoch=0; ///< Эпоха синхронизации.
    float angles[3]={}; ///< Углы Эйлера вокруг X,Y,Z в радианах, корпус FLU.
    bool valid=false; ///< Есть синхронная поза.
    double fc_down_m=NAN; ///< Относительная высота контроллера со знаком вниз на экспозиции, м.
    double heading_offset=NAN; ///< Привязка осей VO к северу для ODOMETRY на этой экспозиции, рад.
    float response=NAN; ///< Отклик принятой пары орто-ФК для VISION_POSITION_DELTA.
    double baro_height_m=NAN, baro_used_boot_s=NAN; ///< Только для выдачи приращений, высота (м) и время ФК (с).
    unsigned baro_series=0; ///< Серия давления на экспозиции, 0 при отсутствии измерения.
};

/** @brief Вход одного кадра. fc_m уже привязана к экспозиции и включает высоту установки. */
struct MetricFrame {
    int id, mode;
    double t, px, py, fc_m;
    unsigned fc_epoch;
    bool tracked, initialized;
    double tilt_t = NAN, down = NAN; ///< Время углов ФК на плате, с, и вертикальная компонента единичного луча.
    MetricPose pose{}; ///< Поза на момент экспозиции.
    double rotation = 0; ///< Поправка направления шага ФК в осях трека, рад.
    double roll = NAN, pitch = NAN, psi = NAN; ///< Крен, тангаж и курс орто-ФК, рад.
    double phase_noise = NAN; ///< Вес штатной оценки на этой экспозиции, NaN отключает окно.
};

/** @brief Итог решения для одного кадра и накопленный путь после этого решения. */
struct MetricResult {
    int frame = -1, mode = 0;
    double t = 0, x = 0, y = 0, dist = 0;
    double h = NAN, laser_m = NAN, fc_m = NAN; ///< Масштаб шага и оба кандидата в метрах.
    double laser_vertical_m = NAN; ///< Вертикальная проекция лазера за интервал, м.
    double laser_zero_m = NAN; ///< Стартовая вертикальная дальность в метрах для текущего запуска VO.
    bool laser_zero_valid = false; ///< Подтверждение нуля JC02 для передачи.
    bool grf_confirmed = false; ///< Согласованный шаг GRF-500 без вычитания нуля.
    double recent_laser_m = NAN, frame_fc_m = NAN; ///< Доступные высоты на экспозиции.
    const char *src = "missing", *reason = "initial";
    uint64_t laser_session = 0, laser_seq = 0;
    MetricPose pose{}; ///< Поза именно этого отложенного решения.
    bool measured=false; ///< Есть измеренный оптический шаг.
    double integral_x=0, integral_y=0; ///< Координаты до оценки положения на прямой, м.
    double current_x=0, current_y=0; ///< Координаты до дополнительного сглаживания, м.
    double mean_age_s=0; ///< Вклад скользящего среднего в запаздывание координат, с.
    double step_x=NAN, step_y=NAN; ///< Измеренный шаг вправо и вперёд до накопления и сглаживания, м.
    double end_height=NAN; ///< Вертикальная дальность в момент экспозиции, м.
};

/** @brief Состояние одного маршрута. Единственный владелец — покадровый поток. */
class MetricTrack {
public:
    enum Fit { PHASE, KLT, ZNCC }; ///< Оценка положения на прямой по выбранному измерителю.
    enum HeightMode { LEGACY_JC02, VERIFIED, GRF_ABSOLUTE }; ///< JC02 без выдачи, JC02 с нулём или GRF-500.
    static constexpr int zero_min_mm = 200, zero_max_mm = 500; ///< Допуск установки на земле, мм.
    /** @param[in] focal_px Фокусное расстояние в пикселях кадра трекера.
     * @param[in] predict_zncc Продлевать метрический трек ZNCC при потере изображения.
     * @param[in] phase Продлевать путь ФК по скорости до короткого разрыва.
     * @param[in] method Профиль сглаживания координат.
     * @param[in] height Режим расчёта масштаба и стартовой отметки. */
    MetricTrack(double focal_px, bool predict_zncc = false, bool phase = false, Fit method = PHASE,
                HeightMode height = LEGACY_JC02)
        : focal(focal_px), predict_loss(predict_zncc), predict_phase(phase), height_mode(height), fit(method) {}
    using Writer = void (*)(const MetricResult &);
    /** @brief Добавляет кадр, завершает готовые шаги в порядке экспозиции.
     * @param[in] frame Новый кадр. @param[in] laser История на момент экспозиции.
     * @param[in] writer Получатель результата, может быть nullptr.
     */
    void update(const MetricFrame &frame, const M01History &laser, Writer writer);
    /** @brief Завершает оставшиеся шаги по сохранённой высоте ФК при остановке.
     * @param[in] writer Получатель результатов, вызывается синхронно.
     */
    void finish(Writer writer);
    /** @return Последний окончательно обработанный кадр, ссылка действует до следующего вызова. */
    const MetricResult &result() const { return total; }
private:
    struct Step {
        MetricFrame frame;
        double begin, dx, dy, fc_m, recent_laser_m;
        const char *skip;
        double offset_x, offset_y; ///< Смещение проекции при изменении высоты, м.
        bool same_epoch; ///< Обе экспозиции относятся к одной эпохе синхронизации.
    };
    struct Tilt { double t, down; };
    std::deque<Tilt> tilts; ///< Углы в шкале CLOCK_MONOTONIC для привязки ответов дальномера.
    M01History project(const M01History &laser, const MetricFrame &frame);
    void resolve(const M01History &laser, const M01History &vertical, double now, bool closing, Writer writer);
    struct MeasuredStep { double dx, dy, distance, dt; }; ///< Метры в осях трека и секунды.
    /** @brief Обновляет историю скорости или продлевает трек при краткой потере.
     * @param[in] step Завершённый шаг в порядке экспозиций.
     */
    void update_prediction(const Step &step);
    std::deque<MeasuredStep> measured; ///< Окно подтверждённых шагов, без прогнозов.
    const double focal;
    const bool predict_loss;
    const bool predict_phase; ///< Продлевать координаты и путь ФК при короткой паузе.
    const HeightMode height_mode; ///< Правило высоты неизменно до конца записи.
    bool grf_active = false; ///< В текущем сеансе принята серия согласованных дальностей.
    struct Ground {
        double t = NAN, m = NAN; ///< Время подтверждения и медиана вертикальной дальности, м.
        uint64_t session = 0; ///< Сеанс датчика, в котором выполнено подтверждение.
        unsigned epoch = 0; ///< Эпоха привязки углов при подтверждении.
    } ground; ///< Ноль для Z хранится отдельно от измерителя высоты для H/f.
    void check_ground(const M01History &laser, const M01History &vertical, const MetricFrame &frame);
    double last_ok_t = NAN; ///< Время последнего измеренного шага ФК, с.
    double start_t = NAN; ///< Время первой экспозиции текущего маршрута.
    MetricFrame previous{};
    bool have_previous = false;
    std::deque<Step> pending;
    double height_bias = NAN; ///< Последняя подтверждённая разность высот JC02 и ФК, м.
    struct Fix {
        double t, x, y, dist; ///< Время, исходные координаты и путь, с и м.
    };
    const Fit fit; ///< Профиль единственного алгоритма текущей записи.
    static constexpr int capacity = 72; ///< Число положений для оценки скорости на прямой.
    Fix fixes[capacity]{}; ///< Кольцо исходных положений, до сглаживания.
    int next = 0, filled = 0; ///< Индекс записи и заполнение кольца.
    double raw_x = 0, raw_y = 0; ///< Интеграл шагов без обратной связи с оценкой положения.
    PhasePosition position{}; ///< История выхода только этого трека орто-ФК.
    /** @brief Оценивает текущее положение по истории прямолинейного движения.
     * @param step Завершённый шаг орто-ФК. */
    void stabilize(const Step &step);
    MetricResult total;
};

/** @brief Высота ФК для масштаба на момент экспозиции.
 * @param[in] capture Время камеры. @param[in] received Время последней позиции на плате.
 * @param[in] aligned ФК синхронизирован и выборка привязана к кадру.
 * @param[in] relative Высота над домашней точкой, м. @param[in] offset Высота установки, м.
 * @return Метры либо NaN, если нет свежей позиции.
 */
double metric_fc_height(double capture, double received, bool aligned, double relative, double offset);

/** @brief Вертикальная компонента луча дальномера, установленного вдоль нижней оси корпуса.
 * @param[in] roll Крен, рад. @param[in] pitch Тангаж, рад.
 * @return Доля дальности, приходящаяся на вертикаль, либо NaN для луча на горизонте и выше.
 */
double metric_beam_down(double roll, double pitch);
