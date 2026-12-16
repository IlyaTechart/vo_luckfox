/** @file ortho_method.h
 * @brief Выбор измерителя на общей ортопаре. Стенд выбирает при старте,
 * в бортовой программе метод задан целью сборки. */
#pragma once
#include "tracker.h"
#ifdef VO_MULTI_REPLAY
/** @brief Возвращает режим единственного трекера процесса.
 * @return Ссылка на режим, установка разрешена только до tracker_reset. */
inline VoAlgorithm &ortho_method()
{
    static VoAlgorithm mode = VO_PHASE;
    return mode;
}
#else
/** @brief Возвращает метод для специализированной программы.
 * @return Идентификатор KLT, ZNCC или фазовой корреляции. */
inline VoAlgorithm ortho_method()
{
#if defined(VO_ORTHO_KLT)
    return VO_KLT;
#elif defined(VO_ORTHO_ZNCC) || defined(VO_USE_CCORR)
    return VO_CCORR;
#else
    return VO_PHASE;
#endif
}
#endif

#ifdef VO_MULTI_REPLAY
/** @brief Статистика независимого измерения сдвига на стенде за один запуск. */
struct OrthoStats {
    unsigned pairs=0;   ///< Проверено пар, включая повторы с другими опорами.
    unsigned valid=0;   ///< Устойчивый максимум или согласие двух окон LK.
    unsigned applied=0; ///< Принято оценок в обработке пар до проверки по кольцу опор.
    bool spatial_only=false; ///< Для диагностики измерять сдвиг без опорной оценки ФК.
};

/** @brief Получить счётчики текущего процесса.
 * @return Статистика однопоточного покадрового повтора. */
inline OrthoStats &ortho_stats()
{
    static OrthoStats state;
    return state;
}
#endif
