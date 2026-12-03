/**
 * @file h265enc.h
 * @brief Аппаратный кодер H.265 (rockit VENC) для просмотра и полётной записи.
 *
 * Как работает:
 *  - главный цикл берёт свободный буфер (h265enc_begin), кладёт в него серый кадр, рисует
 *    пометки и отдаёт буфер на сжатие (h265enc_commit) — ничего не ждёт;
 *  - отдельный поток в цикле вызывает h265enc_run_once: ждёт готовый буфер, сжимает его
 *    и пишет результат в файл/поток (обычно stdout → ssh → ffplay на ПК).
 * При просмотре используются два буфера. Если оба заняты, старый, ещё не сжатый кадр заменяется новым: видео пропускает
 * кадр, а обработка не тормозит. При включённом video_index.csv READY не заменяется:
 * запись использует четыре буфера FIFO. При заполнении пропускается входящий кадр.
 *
 * Перед h265enc_open() должен быть вызван RK_MPI_SYS_Init().
 */
#ifndef H265ENC_H
#define H265ENC_H

#include <atomic>
#include <stdio.h>
#include <stdint.h>
#include <opencv2/core.hpp>

/**
 * @brief Создать канал кодера H.265 и пул буферов NV12.
 * @param w    ширина кадра (кратна 16)
 * @param h    высота кадра
 * @param kbps битрейт, кбит/с
 * @return 0 — успех, -1 — ошибка
 */
int h265enc_open(int w, int h, int kbps);

/**
 * @brief Взять буфер для нового кадра.
 *
 * y и uv «смотрят» прямо на память буфера: всё, что в них нарисовано, попадёт в видео.
 * @param[out] y  плоскость яркости CV_8UC1 w×h
 * @param[out] uv плоскость цвета CV_8UC2 (w/2)×(h/2)
 * @return номер буфера или -1, если свободного нет (кадр видео пропускается)
 */
int h265enc_begin(cv::Mat &y, cv::Mat &uv);

/**
 * @brief dma-buf буфера кадра — чтобы RGA мог писать в него сам (без процессора).
 * @param buf номер буфера из h265enc_begin()
 * @return дескриптор dma-buf
 */
int h265enc_buf_fd(int buf);

/**
 * @brief После записи в буфер устройством (RGA) — сбросить кэш процессора, чтобы процессор увидел
 *        новые данные, а не старые строки из кэша. Перед записью процессором не нужно.
 * @param buf номер буфера из h265enc_begin()
 */
void h265enc_buf_for_cpu(int buf);

/** @brief Синхронно скопировать цветной кадр UYVY в NV12 того же размера через RGA.
 * @param[in] buf Занятый вызывающим буфер кодера из h265enc_begin().
 * @param[in] camera_fd DMA-дескриптор захваченного кадра, действителен до возврата.
 * @param[in] stride_bytes Шаг строки камеры в байтах.
 * @return true при успехе. Перед рисованием вызвать h265enc_buf_for_cpu().
 */
bool h265enc_copy_camera(int buf, int camera_fd, int stride_bytes);

/**
 * @brief Отдать заполненный буфер на сжатие (не ждёт).
 * @param buf номер буфера из h265enc_begin()
 * @param frame_id номер кадра VO; -1 для отладочного потока
 * @param sequence Счётчик V4L2 для контроля пропусков захвата.
 * @param capture_ns время захвата CLOCK_MONOTONIC, нс
 */
void h265enc_commit(int buf, int frame_id=-1, uint64_t capture_ns=0, unsigned sequence=0);

/** @brief Вернуть незаполненный буфер без кодирования (ошибка RGA). @param buf номер буфера. */
void h265enc_cancel(int buf);

/** @brief Журнал подтверждённых записей; задать до запуска потока. @param f открытый video_index.csv или NULL. */
void h265enc_set_index(FILE *f);

/**
 * @brief Для потока видео: дождаться готового буфера, сжать его и записать в out.
 * @param[in] out Заимствованный выход. Для просмотра дескриптор должен быть неблокирующим.
 * @param[in] live При просмотре — флаг работы до возврата функции. При записи файла — nullptr.
 * @return 0 — кадр записан, 1 — вызван h265enc_stop(), -1 — ошибка (или ПК отключился)
 */
int h265enc_run_once(FILE *out, const std::atomic<bool> *live);

/**
 * @brief Разбудить поток видео, чтобы он вышел из h265enc_run_once() (перед завершением).
 */
void h265enc_stop(void);

/**
 * @brief Остановить и удалить канал кодера, освободить память.
 */
void h265enc_close(void);

#endif
