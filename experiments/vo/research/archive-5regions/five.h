/** @file five.h
 * @brief Области матрицы для исследования ФК на ПК. Запуск описан в research/PLAN.md.
 */
#pragma once
#include "phase_pyramid.h"
#include "five_height.h"

inline double five_expansion=NAN; ///< Прогноз на текущую пару в режимах 14–16.

inline const cv::Point five_offset[]={{0,0},{-480,-270},{480,-270},{-480,270},{480,270}}; ///< Смещения центров от оси кадра.
inline int five_stage=0; ///< Номер опыта на ПК. Ноль сохраняет исходное поведение.
inline cv::Mat five_strip; ///< Пять вырезок одной экспозиции, только для однопоточного vo_replay.

/** @brief Выбрать исходную область без изменения дискретизации.
 * @param i Индекс центра (0) или боковой области (1–4). @return Область с запасом 60 пикселей. */
inline cv::Mat five_patch(int i)
{
    return five_strip.rowRange(i*PHASE_PATCH.height,(i+1)*PHASE_PATCH.height);
}

/** @brief Окна предыдущей экспозиции. */
struct FiveHistory {
    cv::Mat left[5]; ///< 64×36 на матрице до уменьшения.
    cv::Mat check[5][2]; ///< Контрольные фрагменты 24×20 вне центральных 64×36.
    cv::Rect spot; ///< Засветка той же экспозиции.
    MaskedPhaseState fine; ///< Кэш окна Ханна.
};

/** @brief Уточнить перенос после штатного центрального сопоставления.
 * @param history Сохранённые окна. @param spot Текущая засветка.
 * @param a,b Ориентации двух экспозиций. @param focal Фокус сетки.
 * @param coarse Сдвиг первого этапа. @param center Принято ли уточнение в центре.
 * @param[in,out] result Сдвиг в горизонтальной плоскости опоры.
 */
void five_update(FiveHistory &history, cv::Rect spot, cv::Matx33d a, cv::Matx33d b,
                 double focal, cv::Point2d coarse, bool center, MaskedPhaseResult &result);
