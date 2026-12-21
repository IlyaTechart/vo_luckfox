/** @file record_ipc.h
 * @brief Отдельные каналы журналов служб при бинарной записи и при vo -rec DIR -rec-sensors 1. */
#pragma once
#include <stdio.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
enum RecordService { REC_FC, REC_RF, REC_SERVICES }; ///< Поставщики журналов.
enum RecordFile { REC_MAV, REC_GPS, REC_IMU, REC_RANGE, REC_RAW, REC_FILES,
                  REC_BEGIN, REC_END }; ///< Номера потоков и границы запуска службы.
typedef struct {
    uint32_t pid;     ///< Идентификатор запуска.
    uint32_t seq;     ///< Последовательный номер с нуля.
    uint32_t channel; ///< Номер потока или служебная метка.
    char data[4096];  ///< До 4 КиБ данных. Размер задаёт пакет сокета.
} RecordMessage;

#ifdef VO_RECORD_IO
/** @brief Подготовить каналы до запуска служб. @param dir Каталог записи. @return 0 или -1. */
int record_links_start(const char *dir);
/** @brief Дождаться последних пакетов после завершения служб. */
void record_links_stop(void);
/** @brief Получить дескриптор для наследования. @param id Поставщик. @return Сокет или -1. */
int record_sender(enum RecordService id);
#else
/** @brief Без общего писателя служба сама открывает журналы.
 * @param id Поставщик. @return -1. */
static inline int record_sender(enum RecordService id) { (void)id; return -1; }
#endif
/** @brief Начать передачу в процессе службы. @param fd Канал журнала. @return 0 или -1. */
int record_client_begin(int fd);
/** @brief Открыть поток службы. @param id Номер журнала. @return Поток или NULL. */
FILE *record_client_open(enum RecordFile id);
/** @brief Отправить признак полной доставки после fclose всех журналов.
 * @param failed Ошибка службы. @return Ноль при успехе. */
int record_client_end(int failed);
#ifdef __cplusplus
}
#endif
