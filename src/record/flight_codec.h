/** @file flight_codec.h
 * @brief Числовые поля бортовых журналов. Восстановление на ПК через tools/flight_unpack.py.
 */
#pragma once
#include <stdint.h>
#include <stdio.h>
#ifdef __cplusplus
extern "C" {
#endif

/** @brief Форматы вывода на ПК. Порядок и сами шаблоны сохраняются в начале каждого файла. */
#define FLIGHT_FORMATS(X) \
 X(Track, "%.4f,%s,%.3f,%.3f,%.3f,%.3f,%s,%d,%.3f,%.3f,%s,%llu,%llu,%.3f,%.3f,%.3f,%.3f,%s,%.3f,%.3f,%.3f\n") \
 X(TrackInfo, "# hfov_deg=%.5f h0_m=%.2f frame_w=%d\n") \
 X(Frame, "%d,%.4f,%d,%s,%.2f,%.2f,%.3f,%d,%d,%d,%d,%d,%s,%.2f,%.3g,%d,%.1f,%.1f,") \
 X(Attitude, "%.2f,%.2f,%.2f,") \
 X(Altitude, "%.2f") \
 X(Age, ",%.0f") \
 X(FrameEnd, ",%s,%.4f,%.4f,%.4f,%.2f,%.3f,%d,%d,%llu,%.9f,%d,%.9f,%.6f,%u,%u,%u,%.9f,%.9f,%d,%d,%.9f,%.9f,%.6f,%.3f,%.9f\n") \
 X(Phase, "%d,%d,%.6f,%s,%s,%d,%d,%.7g,%.7g,%.7g,%.7g,%d,%d,%d,%d,%.8g,%.8g,%.8g,%.7g,%.7g,%.7g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%d,%.7g,%.7g,%.7g") \
 X(Decision, ",%.8g,%.8g,%s,%s\n") \
 X(Corr, "%d,") \
 X(Reference, "%d,%.3f") \
 X(Attempt, ",%s,%s,%d,%d") \
 X(Value, "%.8g") \
 X(Index, "%llu,%d,%llu,%llu,%llu,%zu,%u\n") \
 X(Imu, "%.9f,%u,%u,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n") \
 X(Mav, "%.9f,%s,") \
 X(MavEnd, ",%llu,%s,%d,%.9f,%.6f,%u,%lld,%lld\n") \
 X(Att, "%.3f,%.3f,%.3f,,,,,,,,,,,,,") \
 X(Pos, ",,,%.2f,%.2f,%.7f,%.7f,%.2f,%.2f,%.2f,,,,,,") \
 X(Hud, ",,,,%.2f,,,,,,%.2f,%.2f,%.2f,,,") \
 X(Fix, ",,,,%.2f,%.7f,%.7f,,,,,,,%d,%d,") \
 X(Gps, "%.9f,%llu,%s,%.7f,%.7f,%.3f,%d,%d\n") \
 X(Time, ",,,,,,,,,,,,,,,%llu") \
 X(Range, "%llu,%llu,%llu,%s,%s,%d,%d,") \
 X(Raw, "%llu,%llu,%s,%zu,") \
 X(Status, "frame %d: %.1f fps, prep %.1f ms, vo %.2f ms (klt %.1f ransac %.1f fill %.1f bg %.1f) | pts %d klt %d inl %d new %d feig %.2g fdw %d noise %.1f %s | path X %+.1f Y %+.1f psi %+.2f deg | pred %d lost %d | ref #%d age %d %s\n") \
 X(StatusMav, "     mav: msgs %u crc err %u att %u | roll %+.1f pitch %+.1f yaw %+.1f deg | alt %.1f m | gps fix %d sats %d\n") \
 X(Exposure, "     IMX290 AE: read %.3f ms (%d lines), mean Y %d\n") \
 X(StatusTrack, "     track: X %+.1f m Y %+.1f m | from start %.1f m | path %.1f m | H %.1f m (%s)\n")

#define LOG_ID(key, text) FL_##key, ///< Построить номера по общей таблице.
enum FlightField { FLIGHT_FORMATS(LOG_ID) FL_COUNT };
#undef LOG_ID
#define LOG_FMT(key, text) static const char fmt_##key[] = text; ///< Для проверки аргументов компилятором.
FLIGHT_FORMATS(LOG_FMT)
#undef LOG_FMT

#if defined(VO_RECORD_IO) || defined(VO_SENSOR_LOG)
/** @brief Выбрать формат до старта потоков. @param enable Ненулевой для бинарной записи. */
void flight_mode(int enable);
/** @brief Проверить режим процесса. @return 1 при бинарной записи. */
int flight_binary(void);
/** @brief Записать поля без преобразования чисел в текст.
 * @param f Поток. @param id Код. @param fmt Шаблон. @return Размер или -1. */
int flight_emit(FILE *f, unsigned id, const char *fmt, ...) __attribute__((format(printf,3,4)));
/** @brief Сохранить отложенную строку перед привязкой решения или индекса.
 * @param dst Буфер. @param cap Вместимость. @param id Код. @param fmt Шаблон. @return Размер или -1. */
int flight_pack(char *dst, size_t cap, unsigned id, const char *fmt, ...) __attribute__((format(printf,4,5)));
/** @brief Передать байты UART и конец строки.
 * @param f Поток. @param data Байты. @param size Размер. */
void flight_hex(FILE *f, const uint8_t *data, size_t size);
#define LOG_ROW(f,key,...) flight_emit(f,FL_##key,fmt_##key,__VA_ARGS__) ///< Строка или группа полей.
#define LOG_PACK(b,key,...) flight_pack(b,sizeof(b),FL_##key,fmt_##key,__VA_ARGS__) ///< Отложенная группа.
#else
#define LOG_ROW(f,key,...) fprintf(f,fmt_##key,__VA_ARGS__) ///< Утилиты и повтор на ПК.
#define LOG_PACK(b,key,...) snprintf(b,sizeof(b),fmt_##key,__VA_ARGS__) ///< Текстовая диагностика.
#endif
#ifdef __cplusplus
}
#endif
