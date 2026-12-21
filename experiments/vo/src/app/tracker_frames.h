/** @file tracker_frames.h
 * @brief Подготовка буферов выбранного бортового трекера. Один экземпляр на процесс. */
#pragma once
#include "tracker.h"
#include <string>
/** @return Имя метода для журнала полёта. */
const char *engine_name();
/** @brief Выделить буферы после запуска MPI. @param size Размер яркости. @param cpu Обработка на CPU. @return true при успехе. */
bool engine_open(cv::Size size, bool cpu);
/** @brief Выбрать ячейку для RGA перед захватом. @return Заимствованный DMA-дескриптор до следующего кадра. */
int engine_next_fd();
/** @return Матрица яркости после записи RGA, действует до переиспользования ячейки. */
cv::Mat engine_gray();
/** @brief Подготовить малую копию при необходимости. @param fd DMA яркости или -1. @param gray Текущий кадр. */
void engine_prepare(int fd, const cv::Mat &gray);
/** @brief Передать кадр выбранному трекеру. @param gray Яркость. @param t Время экспозиции, с.
 * @param imu Синхронные углы либо nullptr. @param spot Область лазерной засветки. */
void engine_update(const cv::Mat &gray, double t, const ImuSample *imu, cv::Rect spot);
/** @brief Завершить фоновые задачи и освободить буферы до остановки MPI. */
void engine_close();
/** @brief Применить специфический ключ алгоритма. @param key Имя без минуса. @param value Значение.
 * @return 1 применён, 0 чужой, -1 неверное значение. */
int engine_option(const std::string &key, const char *value);
