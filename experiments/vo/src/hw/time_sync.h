/** @file time_sync.h
 * @brief Связь часов камеры и контроллера по TIMESYNC; без изменения системных часов.
 * Проверка на ПК: desktop/build/mav_sync_test. Все времена внутри — секунды.
 */
#pragma once
#include <math.h>
#include <stdint.h>

/** @brief Окно обменов; смещение определяется обменом с минимальным RTT за последние 8 с. */
struct TimeSync {
    int64_t pending;             ///< ts1 единственного ожидаемого ответа, нс
    double offset[16];          ///< часы контроллера минус CLOCK_MONOTONIC, с
    double rtt[16];             ///< время запроса туда и обратно, с
    double stamp[16];           ///< время получения ответа, CLOCK_MONOTONIC
    unsigned count;             ///< число принятых обменов в текущей эпохе
    unsigned epoch;             ///< меняется при скачке часов контроллера
    double last_offset;         ///< предыдущая оценка для обнаружения перезапуска
};

/** @brief Принять ответ на свой запрос; отбрасывает чужие, повторные и запоздалые ответы.
 * @param s состояние @param echo возвращённый ts1 @param remote tc1, нс @param now приём, с
 * @return 1 — принят; 0 — отвергнут.
 */
static inline int time_sync_reply(TimeSync &s, int64_t echo, int64_t remote, double now)
{
    if (!s.pending || echo != s.pending || remote <= 0) return 0;
    s.pending = 0;
    double sent = echo * 1e-9, rtt = now - sent;
    if (rtt < 0 || rtt > .100) return 0;
    double offset = remote * 1e-9 - (sent + now) * .5;
    // Смена эпохи требует нового накопления, а не плавного «исправления» старого времени.
    if (s.count && fabs(offset - s.last_offset) > .250) {
        unsigned epoch = s.epoch + 1;
        s = TimeSync{};
        s.epoch = epoch;
    }
    int i = s.count++ % 16;
    s.offset[i] = s.last_offset = offset;
    s.rtt[i] = rtt;
    s.stamp[i] = now;
    return 1;
}

/** @brief Получить оценку только после трёх обменов; протухает через 5 с без ответа.
 * @param s состояние @param now текущее время @param offset смещение @param rtt RTT лучшего обмена
 * @return 1 — есть свежая оценка; 0 — синхронизация ещё не готова.
 */
static inline int time_sync_estimate(const TimeSync &s, double now, double &offset, double &rtt)
{
    int best = -1, fresh = 0;
    double latest = 0;
    for (unsigned i = 0; i < s.count && i < 16; ++i) {
        if (now < s.stamp[i] || now - s.stamp[i] > 8.) continue;
        ++fresh;
        if (s.stamp[i] > latest) latest = s.stamp[i];
        if (best < 0 || s.rtt[i] < s.rtt[best]) best = i;
    }
    if (fresh < 3 || now - latest > 5.) return 0;
    offset = s.offset[best]; rtt = s.rtt[best];
    return 1;
}
