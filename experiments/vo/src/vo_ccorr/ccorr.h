/** @file ccorr.h
 * @brief Интерфейс сравнения двух кадров яркости для режима vo -vo-mode ccorr. */
#pragma once
#include <opencv2/core.hpp>

struct MaskedPhaseResult;
constexpr double CCORR_DEFAULT_PEAK_GAP = 0.035; ///< Минимальное преимущество главного пика ZNCC.

/** @brief Найти перенос текстуры по центральному шаблону предыдущего кадра.
 * @param previous Предыдущая выровненная область CV_8UC1.
 * @param current Текущая область тех же размеров и типа.
 * @param scale_x Число исходных пикселей на столбец малой копии.
 * @param scale_y Число исходных пикселей на строку малой копии.
 * @param[in,out] result Сдвиг текстуры, отклик, PSR и отладочная карта.
 * @param debug Построить цветную карту совпадений.
 * @param min_peak_gap Минимальная разница пиков, ноль отключает проверку.
 * @return true при принятом сдвиге, false при потере совпадения. */
bool ccorr_compare(const cv::Mat &previous, const cv::Mat &current, double scale_x,
                   double scale_y, MaskedPhaseResult &result, bool debug,
                   double min_peak_gap = CCORR_DEFAULT_PEAK_GAP);
