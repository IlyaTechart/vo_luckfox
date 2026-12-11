/** @file portable_math.h
 * @brief Матричные операции для ядра Bitcraze на CPU Linux без зависимостей от STM32/CMSIS.
 * Ядро и параметры взяты из bitcraze/crazyflie-firmware, ревизия 7adfec6, GPLv3.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <math.h>
#define NO_DMA_CCM_SAFE_ZERO_INIT
#define GRAVITY_MAGNITUDE 9.81f
#define arm_sin_f32 sinf
#define arm_cos_f32 cosf
#define arm_sqrt sqrtf
#define ASSERT assert
typedef union { struct {float x,y,z;}; float axis[3]; } Axis3f;
typedef struct { unsigned numRows,numCols; float *pData; } arm_matrix_instance_f32;

/** @brief Транспонировать строки. @param a Вход. @param b Отдельный выходной буфер. */
static inline void mat_trans(const arm_matrix_instance_f32 *a, arm_matrix_instance_f32 *b)
{
    for (unsigned i=0;i<a->numRows;++i)
        for (unsigned j=0;j<a->numCols;++j)
            b->pData[j*b->numCols+i]=a->pData[i*a->numCols+j];
}
/** @brief Перемножить две матрицы. @param a Левая. @param b Правая. @param c Отдельный результат. */
static inline void mat_mult(const arm_matrix_instance_f32 *a,const arm_matrix_instance_f32 *b,arm_matrix_instance_f32 *c)
{
    for (unsigned i=0;i<c->numRows;++i)
        for (unsigned j=0;j<c->numCols;++j) {
            float sum=0;
            for (unsigned k=0;k<a->numCols;++k) sum+=a->pData[i*a->numCols+k]*b->pData[k*b->numCols+j];
            c->pData[i*c->numCols+j]=sum;
        }
}
