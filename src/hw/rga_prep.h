/**
 * @file rga_prep.h
 * @brief Подготовка кадра аппаратным блоком RGA: UYVY 1920×1080 → серый кадр нужного размера
 *        (полный 1920×1080 или уменьшенный).
 *
 * RGA (Raster Graphic Acceleration) — отдельный блок чипа для операций с картинками:
 * масштаб, смена формата, поворот, копирование. Он читает кадр прямо из буфера камеры
 * (по dma-buf дескриптору) и пишет результат сразу в память RVE. Процессор только даёт
 * команду и ждёт — сам кадр не читает и не копирует.
 */
#ifndef RGA_PREP_H
#define RGA_PREP_H

#include <opencv2/core.hpp>

/**
 * @brief Запомнить размеры входного и выходного кадров.
 * @param src_w  ширина кадра камеры
 * @param src_h  высота кадра камеры
 * @param src_stride_px длина строки кадра камеры в пикселях (обычно = src_w)
 * @param dst_w  ширина выходного серого кадра (кратна 16)
 * @param dst_h  высота выходного серого кадра
 * @return 0 — успех, -1 — ошибка
 */
int rga_prep_open(int src_w, int src_h, int src_stride_px, int dst_w, int dst_h);

/**
 * @brief Взять из кадра камеры UYVY яркость (и уменьшить, если размер задан меньше).
 *
 * Результат RGA пишет сразу в чужой буфер — обычно в ячейку кадров RVE (rve_lk_slot_fd()),
 * поэтому процессору ничего копировать не нужно.
 * @param src_fd dma-buf дескриптор буфера камеры (camera_fd())
 * @param dst_fd dma-buf дескриптор буфера для серого кадра dst_w×dst_h
 *               (размер не меньше dst_w×dst_h×1,5 — на случай формата NV12)
 * @return 0 — успех, -1 — ошибка RGA
 */
int rga_prep_run(int src_fd, int dst_fd);

/**
 * @brief Освободить промежуточные DMA-буферы фазовой копии до остановки Rockchip MPI.
 */
void rga_prep_close(void);

/**
 * @brief Уменьшить серый кадр (Y400) из одного dma-buf в другой (например, из ячейки RVE
 *        полного кадра в ячейку маленькой копии). Процессор не участвует.
 * @param src_fd dma-buf с серым кадром sw×sh
 * @param sw, sh размер исходного кадра
 * @param dst_fd dma-buf для результата dw×dh
 * @param dw, dh размер результата
 * @return 0 — успех, -1 — ошибка RGA
 */
int rga_scale_gray(int src_fd, int sw, int sh, int dst_fd, int dw, int dh);

/** @brief Синхронно уменьшить яркость 1920×1080 до 64×36 через 320×180.
 * @param[in] gray_fd Дескриптор заполненного Y400 с шагом input.width байт, принадлежит вызывающему.
 * @param[in] input Размер исходной яркости, 1920×1080 либо уже уменьшенные 320×180.
 * @param[out] copy При успехе содержит независимую копию для CPU, действительную после возврата.
 * @return true при успехе. Вызывать последовательно между инициализацией MPI и rga_prep_close().
 */
bool rga_phase_copy(int gray_fd, cv::Size input, cv::Mat &copy);

#endif
