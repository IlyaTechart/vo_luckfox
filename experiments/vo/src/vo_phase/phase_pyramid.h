/** @file phase_pyramid.h
 * @brief Центральные пиксели Full HD для второго этапа орто-ФК. Включение через -phase-pyramid 1.
 */
#pragma once
#include "phase_masked.h"
#include "ortho.h"

inline constexpr int PHASE_RADIUS = 60; ///< Предельный прогноз в пикселях матрицы.
inline const cv::Rect PHASE_PATCH(960-32-PHASE_RADIUS,540-18-PHASE_RADIUS,
                                 64+2*PHASE_RADIUS,36+2*PHASE_RADIUS); ///< Область для всех допустимых окон.
inline const cv::Rect PHASE_CENTER(PHASE_RADIUS,PHASE_RADIUS,64,36); ///< Центр внутри области.

/** @brief Данные последней экспозиции для уточнения соседней пары. */
struct PhasePyramid {
    cv::Mat previous; ///< Только центральные 64×36 в исходном масштабе.
    cv::Rect spot; ///< Маска засветки в координатах камеры.
    MaskedPhaseState fine; ///< Отдельное окно Ханна, чтобы не вытеснять окно первого этапа.
};

/** @brief Проверить режим до копирования центральных пикселей.
 * @param full Размер матрицы камеры. @return true для калиброванной орто-ФК 64×36 на Full HD.
 */
bool phase_pyramid_enabled(cv::Size full);

/** @brief Уточнить уже принятый сдвиг в осях горизонтальной плоскости.
 * @param state Опорное окно и кэш корреляции. @param patch Текущая область PHASE_PATCH.
 * @param spot Засветка на текущей экспозиции. @param a,b Ориентации опоры и текущей камеры.
 * @param focal Фокус полной сетки. @param[in,out] result Перенос и исходные показатели качества.
 * @return true, если применён уточнённый перенос.
 */
bool phase_refine(PhasePyramid &state, const cv::Mat &patch, cv::Rect spot,
                  cv::Matx33d a, cv::Matx33d b, double focal, MaskedPhaseResult &result);

/** @brief Перенести точку матрицы на горизонтальную плоскость в системе опоры.
 * @param rot Матрица из камеры в горизонтальные оси. @param p Точка исходника.
 * @return Луч в долях высоты. */
inline cv::Point2d phase_horizontal_ray(cv::Matx33d rot, cv::Point2d p)
{
    const cv::Point2d u=klt_lens_ray(phase_ortho_lens,p);
    const cv::Vec3d q=rot*cv::Vec3d(u.x,u.y,1);
    if (!(q[2]>1e-5)) return {NAN,NAN};
    return {q[0]/q[2],q[1]/q[2]};
}
