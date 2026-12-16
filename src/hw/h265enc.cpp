/**
 * @file h265enc.cpp
 * @brief Реализация кодера: буферы NV12 → rockit VENC (H.265) → FILE*.
 *
 * Кодер не умеет брать cv::Mat напрямую. Ему нужен кадр в блоке памяти rockit в формате
 * NV12 — так принято хранить видео:
 *  - сначала плоскость Y (яркость), w×h байт;
 *  - потом плоскость UV (цвет), w×h/2 байт: пары U,V на каждый квадрат 2×2 пикселя.
 *
 * У каждого буфера своё состояние:
 *  FREE (свободен) → FILLING (главный цикл рисует) → READY (ждёт сжатия) → ENCODING → FREE.
 * Состояния защищены мьютексом, поток видео спит на условной переменной, пока нет READY.
 */
#include "../record/flight_codec.h"
#include <string.h>
#include <errno.h>
#include <poll.h>
#include <unistd.h>
#include <pthread.h>
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "rk_mpi_venc.h"
#include "h265enc.h"
#ifdef VO_RECORD_IO
#include "../record/record_io.h"
#include "h265_packet.h"
static bool waiting_idr; ///< После разрыва не записываем зависимые кадры.
static unsigned skipped; ///< Пропуски при перегрузке и ожидании IDR.
#endif
#include "rga/im2d.h"

#define VENC_CH  0  ///< номер канала кодера rockit
#define NUM_BUFS 8  ///< Предел очереди при поступлении сразу нескольких экспозиций.

/**
 * @brief Состояние буфера кадра.
 */
enum BufState { FREE, FILLING, READY, ENCODING };

static MB_POOL   pool = MB_INVALID_POOLID;      ///< пул памяти под буферы кадра
static MB_BLK    blks[NUM_BUFS];                ///< буферы кадра NV12
static BufState  state[NUM_BUFS];               ///< состояние каждого буфера
static int active_buffers; ///< Фактическая глубина очереди NV12.
static unsigned sequences[NUM_BUFS]; ///< Номер экспозиции V4L2 для индекса.
static int       ready_buf = -1;                ///< какой буфер ждёт сжатия (-1 — никакой)
static int       stopping = 0;                  ///< 1 — пора выходить из h265enc_run_once
static pthread_mutex_t mtx  = PTHREAD_MUTEX_INITIALIZER;   ///< защищает state, ready_buf, stopping
static pthread_cond_t  cond = PTHREAD_COND_INITIALIZER;    ///< «будильник» потока видео
static int       enc_w, enc_h;                  ///< размер кадра
static int       vir_h;                         ///< высота плоскости Y в памяти (кратна 16)
static int       opened = 0;                    ///< 1 — канал кодера создан

static FILE *index_file=NULL; ///< журнал только реально записанных кадров
static uint64_t video_number=0, video_bytes=0; ///< счётчик кадров и байтов
static int frame_ids[NUM_BUFS]; ///< идентификатор кадра VO
static uint64_t capture_times[NUM_BUFS]; ///< метка камеры, нс

void h265enc_set_index(FILE *f)
{
    index_file=f; video_number=video_bytes=0;
    if (f) fprintf(f,"video_index,frame,capture_ns,encoder_pts_us,byte_offset,byte_length,camera_sequence\n");
}

/** @brief Создать пул и канал кодера. При ошибке вызывающая функция освободит ресурсы.
 * @param w Ширина. @param h Высота. @param kbps Битрейт. @param buffered Расширенная очередь.
 * @return 0 при успехе, -1 при ошибке. */
static int open_encoder(int w, int h, int kbps, bool buffered)
{
    ready_buf=-1; stopping=0;
#ifdef VO_RECORD_IO
    waiting_idr = false;
    skipped = 0;
#endif
    active_buffers = 0;
    const int minimum = index_file ? 4 : 2;
    const int wanted = buffered ? NUM_BUFS : minimum;
    enc_w = w;
    enc_h = h;
    vir_h = (h + 15) & ~15;     // кодер работает блоками 16×16, высоту в памяти выравниваем

    // Буферы NV12: Y (w × vir_h) + UV (w × vir_h / 2). CACHED: процессор пишет в них много.
    MB_POOL_CONFIG_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.u64MBSize   = w * vir_h * 3 / 2;
    pc.u32MBCnt    = wanted;
    pc.enAllocType = MB_ALLOC_TYPE_DMA;
    pc.enRemapMode = MB_REMAP_MODE_CACHED;
    pool = RK_MPI_MB_CreatePool(&pc);
    if (pool == MB_INVALID_POOLID && wanted > minimum) {
        pc.u32MBCnt = minimum;
        pool = RK_MPI_MB_CreatePool(&pc);
    }
    if (pool == MB_INVALID_POOLID) { fprintf(stderr, "h265enc: CreatePool failed\n"); return -1; }
    for (unsigned i = 0; i < pc.u32MBCnt; i++) {
        blks[i] = RK_MPI_MB_GetMB(pool, pc.u64MBSize, RK_FALSE);
        if (!blks[i]) break;
        ++active_buffers;
        if (index_file) {
            auto *base = static_cast<unsigned char *>(RK_MPI_MB_Handle2VirAddr(blks[i]));
            if (!base) { errno = ENOMEM; return -1; }
            memset(base + w*vir_h, 128, w*vir_h/2);
            if (RK_MPI_SYS_MmzFlushCache(blks[i], RK_FALSE) != RK_SUCCESS) { errno = EIO; return -1; }
        }
        state[i] = FREE;
    }
    fprintf(stderr, "encoder: %d input buffers\n", active_buffers);
    if (active_buffers < minimum) return -1;

    // Канал кодера: H.265, вход NV12 (в rockit он называется YUV420SP), постоянный битрейт.
    VENC_CHN_ATTR_S attr;
    memset(&attr, 0, sizeof(attr));
    attr.stVencAttr.enType          = RK_VIDEO_ID_HEVC;
    attr.stVencAttr.u32Profile      = H265E_PROFILE_MAIN;
    attr.stVencAttr.enPixelFormat   = RK_FMT_YUV420SP;
    attr.stVencAttr.u32PicWidth     = w;
    attr.stVencAttr.u32PicHeight    = h;
    attr.stVencAttr.u32VirWidth     = w;
    attr.stVencAttr.u32VirHeight    = vir_h;
    attr.stVencAttr.u32StreamBufCnt = 4;
    attr.stVencAttr.u32BufSize      = w * vir_h;    // память под сжатые кадры, с запасом

    attr.stRcAttr.enRcMode = VENC_RC_MODE_H265CBR;
    attr.stRcAttr.stH265Cbr.u32Gop              = 30;   // I-кадр раз в 30 кадров
    attr.stRcAttr.stH265Cbr.u32BitRate          = kbps;
    attr.stRcAttr.stH265Cbr.u32SrcFrameRateNum  = 30;
    attr.stRcAttr.stH265Cbr.u32SrcFrameRateDen  = 1;
    attr.stRcAttr.stH265Cbr.fr32DstFrameRateNum = 30;
    attr.stRcAttr.stH265Cbr.fr32DstFrameRateDen = 1;

    if (RK_MPI_VENC_CreateChn(VENC_CH, &attr) != RK_SUCCESS) {
        fprintf(stderr, "h265enc: VENC_CreateChn failed\n");
        return -1;
    }
    opened = 1;
    VENC_RECV_PIC_PARAM_S recv;
    memset(&recv, 0, sizeof(recv));
    recv.s32RecvPicNum = -1;    // принимать кадры без ограничения числа
    if (RK_MPI_VENC_StartRecvFrame(VENC_CH, &recv) != RK_SUCCESS) {
        fprintf(stderr, "h265enc: VENC_StartRecvFrame failed\n");
        return -1;
    }
    return 0;
}

int h265enc_begin(cv::Mat &y, cv::Mat &uv)
{
    // Берём свободный буфер. Если свободного нет — забираем ждущий сжатия (READY): старый,
    // ещё не сжатый кадр заменится новым (видео пропустит кадр, зато покажет самое свежее).
    pthread_mutex_lock(&mtx);
    int buf = -1;
    for (int i = 0; i < active_buffers && buf < 0; i++)
        if (state[i] == FREE) buf = i;
    for (int i = 0; i < active_buffers && buf < 0; i++)
        if (!index_file && state[i] == READY) buf = i;
    if (stopping) buf=-1;
    if (buf >= 0) {
        state[buf] = FILLING;
        if (ready_buf == buf) ready_buf = -1;
    }
    pthread_mutex_unlock(&mtx);
    if (buf < 0) return -1;

    // cv::Mat «смотрят» прямо на память буфера: Y в начале, UV — после Y (с учётом vir_h).
    unsigned char *base = (unsigned char *)RK_MPI_MB_Handle2VirAddr(blks[buf]);
    y  = cv::Mat(enc_h, enc_w, CV_8UC1, base, enc_w);
    uv = cv::Mat(enc_h / 2, enc_w / 2, CV_8UC2, base + enc_w * vir_h, enc_w);
    return buf;
}

int h265enc_buf_fd(int buf)
{
    return RK_MPI_MB_Handle2Fd(blks[buf]);
}

bool h265enc_copy_camera(int buf, int camera_fd, int stride_bytes)
{
    const auto src = wrapbuffer_fd(camera_fd, enc_w, enc_h, RK_FORMAT_UYVY_422,
                                   stride_bytes / 2, enc_h);
    // UV начинается после 1088 строк Y даже при видимой высоте 1080.
    const auto dst = wrapbuffer_fd(h265enc_buf_fd(buf), enc_w, enc_h, RK_FORMAT_YCbCr_420_SP,
                                   enc_w, vir_h);
    return imcvtcolor(src, dst, RK_FORMAT_UYVY_422, RK_FORMAT_YCbCr_420_SP) == IM_STATUS_SUCCESS;
}

void h265enc_buf_for_cpu(int buf)
{
    // RK_TRUE = «дальше память будет читать процессор»: старые строки буфера в кэше выбрасываются.
    RK_MPI_SYS_MmzFlushCache(blks[buf], RK_TRUE);
}

void h265enc_cancel(int buf)
{
    pthread_mutex_lock(&mtx); state[buf]=FREE; pthread_mutex_unlock(&mtx);
}

void h265enc_commit(int buf, int frame_id, uint64_t capture_ns, unsigned sequence)
{
    // Процессор писал через кэш — выталкиваем данные в память, чтобы их увидел кодер
    // (RK_FALSE = «дальше память будет читать устройство»).
    RK_MPI_SYS_MmzFlushCache(blks[buf], RK_FALSE);
    pthread_mutex_lock(&mtx);
    sequences[buf] = sequence;
    if (!index_file && ready_buf>=0 && ready_buf!=buf) state[ready_buf]=FREE;
    frame_ids[buf]=frame_id; capture_times[buf]=capture_ns;
    state[buf] = READY;
    if (!index_file || ready_buf < 0) ready_buf = buf;
    pthread_cond_signal(&cond);     // разбудить поток видео
    pthread_mutex_unlock(&mtx);
}

/**
 * @brief Отправить пакет просмотра частями, проверяя отмену даже при заполненном SSH-канале.
 * @param[in] fd Неблокирующий дескриптор потока, открытый вызывающим кодом.
 * @param[in] data Данные кодера, действительны до возврата.
 * @param[in] size Длина пакета в байтах.
 * @param[in] live Флаг работы сеанса.
 * @return 0 при отправке, 1 при остановке, -1 при ошибке канала.
 */
static int write_preview(int fd, const uint8_t *data, size_t size, const std::atomic<bool> &live)
{
    struct pollfd channel = {fd, POLLOUT, 0};
    while (size > 0 && live.load()) {
        ssize_t sent = write(fd, data, size);
        if (sent > 0) {
            data += sent;
            size -= sent;
            continue;
        }
        if (sent < 0 && errno == EINTR) continue;
        if (sent == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) return -1;
        int ready = poll(&channel, 1, 100);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0 || (channel.revents & (POLLERR | POLLHUP | POLLNVAL))) return -1;
    }
    return size == 0 ? 0 : 1;
}

int h265enc_run_once(FILE *out, const std::atomic<bool> *live)
{
    // 1. Ждём готовый буфер.
    pthread_mutex_lock(&mtx);
    while (ready_buf < 0 && !stopping)
        pthread_cond_wait(&cond, &mtx);
    if (stopping && ready_buf<0) { pthread_mutex_unlock(&mtx); return 1; }
    int buf = ready_buf;
    ready_buf = -1;
    if (index_file) {
        for (int i = 0; i < active_buffers; ++i)
            if (i != buf && state[i] == READY &&
                (ready_buf < 0 || frame_ids[i] < frame_ids[ready_buf])) ready_buf = i;
    }
    unsigned sequence = sequences[buf];
    int frame_id=frame_ids[buf];
    uint64_t capture_ns=capture_times[buf];
    state[buf] = ENCODING;
    pthread_mutex_unlock(&mtx);

    // 2. Описываем кадр для кодера и сжимаем (таймаут 1000 мс).
    VIDEO_FRAME_INFO_S vframe;
    memset(&vframe, 0, sizeof(vframe));
    vframe.stVFrame.pMbBlk        = blks[buf];
    vframe.stVFrame.u64PTS = capture_ns/1000;
    vframe.stVFrame.u32Width      = enc_w;
    vframe.stVFrame.u32Height     = enc_h;
    vframe.stVFrame.u32VirWidth   = enc_w;
    vframe.stVFrame.u32VirHeight  = vir_h;
    vframe.stVFrame.enPixelFormat = RK_FMT_YUV420SP;

    VENC_STREAM_S stream;
    VENC_PACK_S   pack;
    memset(&stream, 0, sizeof(stream));
    memset(&pack, 0, sizeof(pack));
    stream.pstPack = &pack;
    int ok = RK_MPI_VENC_SendFrame(VENC_CH, &vframe, 1000) == RK_SUCCESS &&
             RK_MPI_VENC_GetStream(VENC_CH, &stream, 1000) == RK_SUCCESS;

    // 3. Буфер кадра больше не нужен кодеру — освобождаем.
    pthread_mutex_lock(&mtx);
    state[buf] = FREE;
    pthread_mutex_unlock(&mtx);
    if (!ok) return -1;

    // 4. Пишем сжатые данные и возвращаем их память кодеру.
    // На этой версии rockit Handle2VirAddr уже даёт начало пакета (как в примере SDK):
    // прибавление u32Offset повторно повреждает H.265 — проверено полным декодированием.
    size_t len = pack.u32Len;
    auto *data = static_cast<const uint8_t *>(RK_MPI_MB_Handle2VirAddr(pack.pMbBlk));
    if (!data || !len) {
        RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
        errno = EIO;
        return -1;
    }
    if (live) {
        int result = write_preview(fileno(out), data, len, *live);
        RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
        return result;
    }
    char row[192];
    int accepted = 0;
    int chars = 0;
    if (index_file) {
        chars = LOG_PACK(row,Index,
            (unsigned long long)video_number,frame_id,(unsigned long long)capture_ns,
            (unsigned long long)pack.u64PTS,(unsigned long long)video_bytes,len,sequence);
        if (chars <= 0 || (size_t)chars >= sizeof(row)) accepted = -1;
#ifdef VO_RECORD_IO
        else if (waiting_idr && !h265_is_idr(data, len)) {
            ++skipped;
            RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
            return 0;
        } else {
            accepted = record_video(data, len, row, (size_t)chars);
            if (accepted == RECORD_VIDEO_DROPPED) {
                ++skipped;
                RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
                // Один запрос на разрыв. При длительном заторе не требуем тяжёлый IDR на каждом кадре.
                if (!waiting_idr) {
                    waiting_idr = true;
                    fprintf(stderr, "video: recorder busy, waiting for IDR\n");
                    if (RK_MPI_VENC_RequestIDR(VENC_CH, RK_TRUE) != RK_SUCCESS)
                        fprintf(stderr, "video: IDR request failed\n");
                }
                return 0;
            }
            waiting_idr = false;
        }
#endif
    }
    if (!accepted) {
        // Вне сеанса регистратора остаётся обычный вывод stdio.
        accepted = fwrite(data, 1, len, out) == len && !fflush(out) ? 1 : -1;
        if (accepted > 0 && index_file &&
            (fwrite(row, 1, chars, index_file) != (size_t)chars || fflush(index_file)))
            accepted = -1;
    }
    if (accepted > 0) { ++video_number; video_bytes += len; }
    RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
    return accepted > 0 ? 0 : -1;
}

int h265enc_open(int w, int h, int kbps, bool buffered)
{
    if (opened || pool != MB_INVALID_POOLID) { errno = EBUSY; return -1; }
    int rc = open_encoder(w, h, kbps, buffered);
    if (rc < 0) {
        int err = errno;
        h265enc_close();
        errno = err;
    }
    return rc;
}

void h265enc_stop(void)
{
    pthread_mutex_lock(&mtx);
    stopping = 1;
    pthread_cond_broadcast(&cond);
    pthread_mutex_unlock(&mtx);
}

void h265enc_close(void)
{
#ifdef VO_RECORD_IO
    if (skipped) fprintf(stderr, "video: skipped %u frames due to recorder backlog\n", skipped);
    skipped = 0;
#endif
    if (opened) {
        RK_MPI_VENC_StopRecvFrame(VENC_CH);
        RK_MPI_VENC_DestroyChn(VENC_CH);
        opened = 0;
    }
    for (int i = 0; i < active_buffers; i++)
        if (blks[i]) { RK_MPI_MB_ReleaseMB(blks[i]); blks[i] = NULL; }
    active_buffers = 0;
    if (pool != MB_INVALID_POOLID) { RK_MPI_MB_DestroyPool(pool); pool = MB_INVALID_POOLID; }
}
