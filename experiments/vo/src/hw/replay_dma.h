/** @file replay_dma.h
 * @brief Аппаратный приём полных кадров Y400 в vo_replay на RV1106.
 * Вызвать open перед созданием трекера, затем begin и finish для каждой экспозиции.
 */
#pragma once
#include <opencv2/core.hpp>

/** @brief Запускает MPI, выделяет два блока CMA и проверяет точность RGA.
 * @param size Размер плоскости Y без дополнения строк.
 * @return true при готовности. Функции рассчитаны на один поток и один сеанс.
 */
bool replay_dma_open(cv::Size size);

/** @brief Начинает запись следующего кадра процессором из сокета или stdin.
 * @return Адрес для записи ровно size.area() байт либо nullptr при ошибке.
 */
unsigned char *replay_dma_begin();

/** @brief Передаёт заполненный кадр через RGA и открывает результат для чтения CPU.
 * @return Представление Y400 до следующего begin или close, при ошибке пустая матрица.
 */
cv::Mat replay_dma_finish();

/** @brief Освобождает буферы и останавливает MPI после закрытия всех экземпляров RVE.
 * Можно вызывать при обрыве входа между begin и finish.
 */
void replay_dma_close();
