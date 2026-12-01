/** @file rve_corners.h
 * @brief Подготовка уменьшенной яркости и аппаратных кандидатов Shi–Tomasi для восстановления KLT.
 */
#pragma once
#include <opencv2/core.hpp>
#include <vector>

/** @brief Уменьшает кадр из DMA-буфера RVE через RGA и запрашивает углы у IVE.
 * @param[in] fd Заимствованный dma-buf яркости без отступов между строками.
 * @param[in] full Размер исходного кадра. @param[in] size Размер копии с целым масштабом.
 * @param[out] small Независимая копия для CPU, пустая при ошибке подготовки яркости.
 * @param[out] seeds Координаты углов на копии, действительны при успехе.
 * @return true при завершении детектора, включая пустой результат. Только из потока трекера при открытом RVE.
 */
bool rve_corners(int fd, cv::Size full, cv::Size size, cv::Mat &small, std::vector<cv::Point> &seeds);

/** @brief Освобождает рабочие DMA-буферы после последнего запроса, до завершения MPI. */
void rve_corners_close();
