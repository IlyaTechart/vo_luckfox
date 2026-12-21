/**
 * @file rga_prep.cpp
 * @brief Реализация подготовки кадра на RGA (librga, интерфейс im2d).
 *
 * Работа с librga состоит из двух шагов:
 *  1. «Обернуть» память в описание rga_buffer_t (wrapbuffer_fd): какой dma-buf, размер,
 *     длина строки, формат пикселей;
 *  2. Вызвать операцию, например imresize(src, dst): RGA сам масштабирует и, если форматы
 *     src и dst разные, переводит из одного в другой.
 *
 * Если размеры входа и выхода совпадают (обработка в полном разрешении), RGA ничего не масштабирует,
 * а только вынимает яркость.
 *
 * Выходной формат — RK_FORMAT_YCbCr_400: только яркость, 1 байт на пиксель, то есть сразу
 * серый кадр. Если этот RGA так не умеет, переходим на NV12 (YCbCr_420_SP): там в начале
 * буфера тоже лежит плоскость яркости, а цветную часть мы просто не читаем.
 */
#include <stdio.h>
#include <string.h>
#include "rga/im2d.h"
#include "rga/rga.h"
#include "rga_prep.h"
#include "../vo/phase_size.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_mmz.h"

static int     sw, sh, s_stride;            ///< размер кадра камеры и длина строки (пикселей)
static int     dw, dh;                      ///< размер выходного кадра
static int     dst_fmt = RK_FORMAT_YCbCr_400;   ///< выходной формат RGA (см. описание файла)

int rga_prep_open(int src_w, int src_h, int src_stride_px, int dst_w, int dst_h)
{
    sw = src_w; sh = src_h; s_stride = src_stride_px;
    dw = dst_w; dh = dst_h;
    return 0;
}

int rga_prep_run(int src_fd, int dst_fd)
{
    // Описание входа: кадр камеры UYVY, строка s_stride пикселей.
    rga_buffer_t src = wrapbuffer_fd(src_fd, sw, sh, RK_FORMAT_UYVY_422, s_stride, sh);
    rga_buffer_t dst = wrapbuffer_fd(dst_fd, dw, dh, dst_fmt);

    // Масштаб + смена формата за один проход. Процессор ждёт, пока RGA закончит (sync).
    IM_STATUS ret = imresize(src, dst);
    if (ret != IM_STATUS_SUCCESS && dst_fmt == RK_FORMAT_YCbCr_400) {
        // Этот RGA не умеет выдавать «только яркость» — пробуем NV12.
        fprintf(stderr, "rga_prep: Y400 output failed (%s), switching to NV12\n", imStrError(ret));
        dst_fmt = RK_FORMAT_YCbCr_420_SP;
        dst = wrapbuffer_fd(dst_fd, dw, dh, dst_fmt);
        ret = imresize(src, dst);
    }
    if (ret != IM_STATUS_SUCCESS) {
        fprintf(stderr, "rga_prep: imresize failed: %s\n", imStrError(ret));
        return -1;
    }
    // В начале буфера — яркость dw×dh (в обоих форматах). Кэш перед чтением процессором
    // обновляет владелец буфера (rve_lk_slot_mat).
    return 0;
}

int rga_scale_gray(int src_fd, int sw, int sh, int dst_fd, int dw, int dh)
{
    rga_buffer_t src = wrapbuffer_fd(src_fd, sw, sh, RK_FORMAT_YCbCr_400);
    rga_buffer_t dst = wrapbuffer_fd(dst_fd, dw, dh, RK_FORMAT_YCbCr_400);
    IM_STATUS ret = imresize(src, dst);
    if (ret != IM_STATUS_SUCCESS) {
        fprintf(stderr, "rga_scale_gray: imresize failed: %s\n", imStrError(ret));
        return -1;
    }
    return 0;
}

static MB_BLK phase_mid = nullptr; ///< Промежуточная яркость 320×180, доступна только RGA.
static MB_BLK phase_dst = nullptr; ///< Выход 64×36, после RGA читается процессором.

bool rga_phase_copy(int gray_fd, cv::Size input, cv::Mat &copy)
{
    const cv::Size mid_size(320,180);
    const cv::Size size = PHASE_DEFAULT_SIZE;
    const unsigned bytes = size.area();
    const bool full = input == cv::Size(1920,1080);
    if (!full && input != mid_size) return false;
    if (full && !phase_mid && RK_MPI_MMZ_Alloc(&phase_mid, mid_size.area(), RK_MMZ_ALLOC_TYPE_CMA) != 0)
        return false;
    if (!phase_dst && RK_MPI_MMZ_Alloc(&phase_dst, bytes, RK_MMZ_ALLOC_TYPE_CMA | RK_MMZ_ALLOC_CACHEABLE) != 0)
        return false;
    int mid = gray_fd;
    if (full) {
        mid = RK_MPI_MMZ_Handle2Fd(phase_mid);
        if (mid < 0 || rga_scale_gray(gray_fd, input.width, input.height, mid, mid_size.width, mid_size.height) < 0)
            return false;
    }
    int dst = RK_MPI_MMZ_Handle2Fd(phase_dst);
    void *pixels = RK_MPI_MB_Handle2VirAddr(phase_dst);
    if (!pixels || dst < 0 ||
        rga_scale_gray(mid, mid_size.width, mid_size.height, dst, size.width, size.height) < 0)
        return false;

    copy.create(size, CV_8UC1);
    if (RK_MPI_MMZ_FlushCacheStart(phase_dst, 0, bytes, RK_MMZ_SYNC_READONLY) != 0)
        return false;
    cv::Mat(size, CV_8UC1, pixels).copyTo(copy);
    return RK_MPI_MMZ_FlushCacheEnd(phase_dst, 0, bytes, RK_MMZ_SYNC_READONLY) == 0;
}

void rga_prep_close(void)
{
    if (phase_dst) RK_MPI_MMZ_Free(phase_dst);
    if (phase_mid) RK_MPI_MMZ_Free(phase_mid);
    phase_dst = phase_mid = nullptr;
}
