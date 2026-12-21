/** @file phase_profile.h
 * @brief Замер затрат орто-ФК. VO_PHASE_PROFILE=1 включает вывод в stderr после кадра.
 */
#pragma once
#include <cstdio>
#include <cstdlib>
#include <ctime>

/** @brief Время работы по монотонным часам в мс, включая повторные попытки за кадр. */
struct PhaseProfile {
    double heading, spot, resize; ///< Поворот, пятно и подготовка копии.
    double blur, ortho, rect, fft; ///< Фильтрация, обе проекции, прямоугольник и корреляция.
    double metric; ///< Перевод в метры вместе с выдачей готовых строк.
    int attempts; ///< Число вызовов алгоритма на экспозиции.
};

/** @brief Узнать режим профилирования. @return Включены ли замеры. */
inline bool phase_profile_enabled()
{
    static const bool enabled = [] {
        const char *v = std::getenv("VO_PHASE_PROFILE");
        return v && v[0]=='1' && !v[1];
    }();
    return enabled;
}

/** @brief Часы для профилирования. @return Миллисекунды либо ноль при выключенной диагностике. */
inline double phase_clock()
{
    if (!phase_profile_enabled()) return 0;
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec*1000.0 + ts.tv_nsec*1e-6;
}

/** @brief Накопитель в потоке трекера. @return Статистика текущей экспозиции. */
inline PhaseProfile &phase_profile()
{
    static thread_local PhaseProfile p{};
    return p;
}

/** @brief Сохранить замер за кадр. @param id Номер экспозиции. */
inline void phase_report(int id)
{
    const PhaseProfile &p = phase_profile();
    if (phase_profile_enabled())
        std::fprintf(stderr, "PROFILE,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                     id,p.attempts,p.heading,p.spot,p.resize,p.blur,p.ortho,p.rect,p.fft,p.metric);
}
