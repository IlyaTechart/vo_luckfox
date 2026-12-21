/**
 * @file phase_masked.h
 * @brief Маскированная фазовая корреляция с компенсацией относительного вращения.
 */
#ifndef PHASE_MASKED_H
#define PHASE_MASKED_H

#include "camera_attitude.h"
struct ImuSample;
#include "../vo_ccorr/ccorr.h"
#include <limits>
#include <opencv2/core.hpp>

/** @brief Результат одной пары кадров. */
struct MaskedPhaseResult {
#ifdef VO_PEAK_PROBE
    double fine_weight=1; ///< Вес локального измерения в отдельной сборке для ПК.
#endif
    cv::Point2d delta = {0,0};  ///< Сдвиг текстуры в пикселях исходного кадра.
    double min_response = std::numeric_limits<double>::quiet_NaN(); ///< Порог отклика на этой паре, NaN без измерения.
    double response = 0;        ///< Высота нормированного корреляционного пика.
    double overlap = 0;         ///< Доля настоящих пикселей после выравнивания.
    double crop = 0;            ///< Доля кадра в наибольшем прямоугольнике без границ.
    double psr = 0;             ///< Превышение пика над боковым фоном в σ.
    double reference_yaw = 0;   ///< Курс предыдущего кадра: оси найденного сдвига.
    int ready = 0;              ///< 1 — есть пара с одинаковой доступностью IMU.
    int accepted = 0;           ///< 1 — измерение прошло все пороги.
    cv::Mat previous;           ///< Отладка: предыдущая копия, только при debug=1.
    cv::Mat aligned;            ///< Отладка: выровненная текущая копия.
    cv::Mat mask;               ///< Отладка: настоящие пиксели текущей копии.
    cv::Mat peak;               ///< Отладка: корреляционная поверхность с главным пиком.
    cv::Vec3d trace_angles = {NAN,NAN,NAN}; ///< Изменения применённых углов IMU, градусы.
    cv::Rect roi;               ///< Общий прямоугольник корреляции.
};

/** @brief Состояние между кадрами. */
struct MaskedPhaseState {
    cv::Mat hann; ///< Окно Ханна для последнего малого ROI, общее для копий состояния.
    cv::Mat previous;           ///< Предыдущая уменьшенная копия CV_8U.
#ifdef VO_PHASE_ORTHO
    cv::Mat rectify_map, rectify_valid; ///< Карта и маска неизменной оптики, общие с опорами.
    cv::Point2d rectify_spacing; ///< Угловой шаг рабочей сетки по двум осям.
#endif
    cv::Matx33d previous_r = cv::Matx33d::eye(); ///< Ориентация предыдущего кадра.
    double trace_roll = 0, trace_pitch = 0; ///< Углы опоры после фильтрации для журнала.
    double yaw = 0;             ///< Курс предыдущего кадра.
    int previous_imu = 0;       ///< Была ли доступна IMU на предыдущем кадре.
    int ready = 0;              ///< 1 — previous заполнен.
    ImuAxes imu_axes = ImuAxes::Camera; ///< Система входных наклонов для компенсации вращения.
    int width = 0;              ///< Ширина уменьшенной копии.
    double min_response = 0.2;  ///< Минимальный корреляционный отклик.
    double ccorr_min_peak_gap = CCORR_DEFAULT_PEAK_GAP; ///< Требуемая разница между двумя пиками ZNCC.
    double min_overlap = 0.5;   ///< Минимальная доля настоящего изображения.
    double min_crop = 0.2;      ///< Минимальная доля прямоугольника корреляции.
    double min_psr = 60;        ///< Минимальное отношение пика к боковому фону.
};

/** @brief Задать размер и пороги нового исследовательского расчёта.
 * @param[out] state состояние @param width ширина копии @param response минимальный отклик
 * @param overlap минимальное перекрытие @param crop минимальный прямоугольник @param psr минимальный PSR. */
void masked_phase_init(MaskedPhaseState &state, int width, double response,
                       double overlap, double crop, double psr);

/** @brief Передать трекеру готовую малую яркость без владения исходным кадром.
 * @param copy Копия размера phase_source_size. @param full Размер кадра камеры.
 * @param t Время экспозиции. @param imu Углы или nullptr. @param spot Засветка в полном кадре.
 * @param patch Центральная область PHASE_PATCH без уменьшения либо пустая матрица. */
void phase_update_prepared(const cv::Mat &copy, cv::Size full, double t, const ImuSample *imu,
                           cv::Rect spot, const cv::Mat &patch = {});

/** @brief Размер входной копии до выравнивания или ортопроекции.
 * @param full Размер исходника. @param width Ширина сетки ФК. @return Размер яркости для одной экспозиции. */
cv::Size phase_source_size(cv::Size full, int width);

/** @brief Уменьшает яркость с усреднением площади для входа фазовой корреляции.
 * @param[in] gray Исходный кадр CV_8UC1, допускается шаг строки с выравниванием.
 * @param[out] small Малая копия в отдельном буфере.
 * @param[in] size Размер входа до орто-проекции.
 */
void phase_resize_area(const cv::Mat &gray, cv::Mat &small, cv::Size size);

/** @brief Убрать мелкие детали по выбранным осям копии 128×72.
 * @param src Кадр CV_8U. @param[out] dst Результат CV_32F. @param kx,ky Длины ядра (1 или 7). */
void phase_filter_small(const cv::Mat &src,cv::Mat &dst,int kx,int ky);


/** @brief Обработать кадр и сравнить его с предыдущим.
 * @param[in,out] state состояние @param gray серый кадр @param focal фокус в пикселях кадра
 * @param imu_valid 1 — углы доступны @param roll крен, рад @param pitch тангаж, рад @param yaw курс, рад
 * @param[out] result измерение и диагностика @param debug 1 — сохранить маленькие изображения для JPEG
 * @param prediction ожидаемый сдвиг текстуры в осях опоры, пиксели; только подсказка поиска
 * @param spot Область засветки на исходном текущем кадре, пустая при отсутствии пятна.
 * @return время вычислений без рисования, мс. */
double masked_phase_update(MaskedPhaseState &state, const cv::Mat &gray, double focal,
                           int imu_valid, double roll, double pitch, double yaw,
                           MaskedPhaseResult &result, int debug = 0,
                           cv::Point2d prediction = cv::Point2d(), cv::Rect spot = cv::Rect());

/** @overload
 * @param[in] scaled Готовая малая копия CV_8UC1, только на время вызова.
 * Если размеры или формат не подходят, используется программное уменьшение gray.
 * @param full Размер исходного кадра, когда передана только подготовленная копия.
 */
double masked_phase_update(MaskedPhaseState &state, const cv::Mat &gray, double focal,
                           int imu_valid, double roll, double pitch, double yaw,
                           MaskedPhaseResult &result, int debug, cv::Point2d prediction,
                           cv::Rect spot, const cv::Mat &scaled, cv::Size full = {});

/** @brief Измерить перенос текстуры на всём изображении в исходном разрешении.
 * @param[in] previous Предыдущий одноканальный кадр CV_8UC1, минимум 2×2.
 * @param[in] current Текущий кадр того же размера и типа. Обе матрицы принадлежат вызывающему.
 * @param[out] shift Сдвиг от предыдущего кадра к текущему в пикселях (+x вправо, +y вниз).
 * @param[out] response Отклик OpenCV по окрестности пика 5×5. Если хотя бы один кадр
 * однородный, отклик и сдвиг равны нулю.
 * @return true при положительном отклике. Порог доверия выбирает вызывающий код.
 */
bool phase_compare_full_frame(const cv::Mat &previous, const cv::Mat &current,
                              cv::Point2d &shift, double &response);

#endif
