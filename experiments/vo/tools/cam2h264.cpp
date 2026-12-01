/**
 * @file cam2h264.cpp
 * @brief cam2h264 — видео с камеры в H.264 для записи и просмотра на ПК.
 *
 * Цепочка: камера `/dev/video0` (UYVY 1920×1080, 30 кадров/с) → аппаратный кодер H.264
 * платы (библиотека rockit, модуль VENC) → stdout.
 *
 * Процессор кадр не читает и не копирует. Память под кадры выделяет rockit, камера пишет
 * кадр прямо в неё (режим V4L2_MEMORY_DMABUF), а кодер читает оттуда же. Поэтому программа
 * почти не нагружает процессор.
 *
 * Запуск (с ПК):
 *  - запись в файл:   `./scripts/record.sh имя` (внутри: `ssh luckfox /userdata/cam2h264 > файл`);
 *  - живой просмотр:  `ssh luckfox /userdata/cam2h264 | ffplay -fflags nobuffer -flags low_delay -framerate 30 -f h264 -`
 *
 * Опции:
 *  - `-b <Мбит/с>` — битрейт (по умолчанию 8);
 *  - `-n <кадров>` — остановиться после N кадров (по умолчанию работать до Ctrl+C).
 *
 * В stdout идёт только видеопоток H.264, все сообщения — в stderr.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include "rk_mpi_sys.h"     // rockit: инициализация системы
#include "rk_mpi_mb.h"      // rockit: блоки памяти (MB = memory block) и пулы
#include "rk_mpi_venc.h"    // rockit: видеокодер

#define DEV_NAME  "/dev/video0" ///< устройство камеры (драйвер rkcif)
#define CAM_W     1920          ///< ширина кадра, пикселей
#define CAM_H     1080          ///< высота кадра, пикселей
#define CAM_FPS   30            ///< кадров в секунду (так работает камера)
#define NUM_BUFS  4             ///< число буферов кадров, общих для камеры и кодера
#define VENC_CH   0             ///< номер канала кодера rockit (у нас один канал)

static MB_POOL pool = MB_INVALID_POOLID;  ///< пул памяти rockit, из которого берутся буферы кадров
static MB_BLK  blks[NUM_BUFS];            ///< буферы кадров: камера пишет, кодер читает (одна и та же память)
static int     fd = -1;                   ///< дескриптор открытого /dev/video0 (-1 — не открыт)
static volatile int running = 1;          ///< 1 — работаем, 0 — пора выходить

/**
 * @brief Обработчик SIGINT (Ctrl+C), SIGTERM и SIGPIPE.
 *
 * SIGPIPE приходит, когда читатель stdout (ssh на ПК) закрыл соединение.
 * Во всех случаях просим главный цикл закончить текущий кадр и выйти.
 * @param sig номер сигнала (не используется)
 */
static void on_signal(int sig)
{
    (void)sig;
    running = 0;
}

/**
 * @brief Текущее время в секундах (монотонные часы, для замера fps и меток времени кадров).
 * @return время в секундах от произвольной точки отсчёта
 */
static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/**
 * @brief Открыть камеру, выделить общие с кодером буферы и запустить захват.
 *
 * В отличие от main.cpp, здесь буферы выделяет не драйвер камеры, а rockit
 * (RK_MPI_MB_CreatePool). Камере передаётся только их «номер» — dma-buf дескриптор
 * (режим V4L2_MEMORY_DMABUF). Так камера пишет кадр прямо в память, которую потом
 * читает кодер, и копировать ничего не нужно.
 *
 * Пробовали и наоборот (буферы камеры обернуть для кодера через RK_MPI_SYS_CreateMB),
 * но такие кадры кодер rockit не принимает.
 * @return 0 — успех, -1 — ошибка
 */
static int camera_open(void)
{
    fd = open(DEV_NAME, O_RDWR);
    if (fd < 0) { perror("open " DEV_NAME); return -1; }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width       = CAM_W;
    fmt.fmt.pix_mp.height      = CAM_H;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_UYVY;
    fmt.fmt.pix_mp.field       = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes  = 1;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) { perror("VIDIOC_S_FMT"); return -1; }
    // Драйвер rkcif требует буфер на высоту, округлённую вверх до кратной 16 (1088 строк),
    // хотя кадр занимает 1080. С буфером ровно на 1080 строк VIDIOC_QBUF вернёт EINVAL.
    unsigned size = fmt.fmt.pix_mp.plane_fmt[0].bytesperline * ((CAM_H + 15) & ~15);

    // Пул из NUM_BUFS блоков памяти DMA (физически непрерывная память, доступная устройствам).
    MB_POOL_CONFIG_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.u64MBSize   = size;
    pc.u32MBCnt    = NUM_BUFS;
    pc.enAllocType = MB_ALLOC_TYPE_DMA;
    pool = RK_MPI_MB_CreatePool(&pc);
    if (pool == MB_INVALID_POOLID) { fprintf(stderr, "RK_MPI_MB_CreatePool failed\n"); return -1; }

    // Говорим драйверу камеры: буферы будут чужие (DMABUF), выделять свои не нужно.
    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count  = NUM_BUFS;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_DMABUF;
    if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("VIDIOC_REQBUFS"); return -1; }

    for (int i = 0; i < NUM_BUFS; i++) {
        blks[i] = RK_MPI_MB_GetMB(pool, size, RK_TRUE);
        if (!blks[i]) { fprintf(stderr, "RK_MPI_MB_GetMB failed\n"); return -1; }

        // Отдаём камере пустой буфер: его dma-buf дескриптор и размер.
        struct v4l2_buffer buf;
        struct v4l2_plane  planes[1];
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory   = V4L2_MEMORY_DMABUF;
        buf.index    = i;
        buf.m.planes = planes;
        buf.length   = 1;
        planes[0].m.fd   = RK_MPI_MB_Handle2Fd(blks[i]);
        planes[0].length = size;
        if (ioctl(fd, VIDIOC_QBUF, &buf) < 0) { perror("VIDIOC_QBUF"); return -1; }
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) { perror("VIDIOC_STREAMON"); return -1; }
    return 0;
}

/**
 * @brief Остановить захват, закрыть камеру и вернуть буферы в rockit.
 *
 * Можно вызывать и после неудачного camera_open(): освобождается только то, что успели создать.
 */
static void camera_close(void)
{
    if (fd >= 0) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        ioctl(fd, VIDIOC_STREAMOFF, &type);
        close(fd);
        fd = -1;
    }
    for (int i = 0; i < NUM_BUFS; i++)
        if (blks[i]) RK_MPI_MB_ReleaseMB(blks[i]);
    if (pool != MB_INVALID_POOLID) RK_MPI_MB_DestroyPool(pool);
}

/**
 * @brief Создать и запустить канал аппаратного кодера H.264.
 *
 * Настройки: вход UYVY 1920×1080, профиль High, постоянный битрейт (CBR),
 * опорный I-кадр раз в секунду. I-кадр — это полный кадр, с него можно начать
 * просмотр; остальные кадры хранят только изменения относительно предыдущих.
 * @param kbps битрейт, кбит/с
 * @return 0 — успех, -1 — ошибка
 */
static int encoder_open(int kbps)
{
    VENC_CHN_ATTR_S attr;
    memset(&attr, 0, sizeof(attr));
    attr.stVencAttr.enType          = RK_VIDEO_ID_AVC;      // AVC = H.264
    attr.stVencAttr.u32Profile      = H264E_PROFILE_HIGH;
    attr.stVencAttr.enPixelFormat   = RK_FMT_YUV422_UYVY;   // формат входа — как отдаёт камера
    attr.stVencAttr.u32PicWidth     = CAM_W;
    attr.stVencAttr.u32PicHeight    = CAM_H;
    attr.stVencAttr.u32VirWidth     = CAM_W;    // длина строки в памяти, в пикселях
    attr.stVencAttr.u32VirHeight    = CAM_H;
    attr.stVencAttr.u32StreamBufCnt = 4;        // буферов под готовые сжатые кадры
    attr.stVencAttr.u32BufSize      = CAM_W * CAM_H;    // размер памяти под сжатый поток, с запасом

    attr.stRcAttr.enRcMode = VENC_RC_MODE_H264CBR;  // CBR: держать битрейт постоянным
    attr.stRcAttr.stH264Cbr.u32Gop              = CAM_FPS;  // I-кадр каждые 30 кадров = раз в секунду
    attr.stRcAttr.stH264Cbr.u32BitRate          = kbps;
    attr.stRcAttr.stH264Cbr.u32SrcFrameRateNum  = CAM_FPS;  // fps на входе и на выходе одинаковы
    attr.stRcAttr.stH264Cbr.u32SrcFrameRateDen  = 1;
    attr.stRcAttr.stH264Cbr.fr32DstFrameRateNum = CAM_FPS;
    attr.stRcAttr.stH264Cbr.fr32DstFrameRateDen = 1;

    if (RK_MPI_VENC_CreateChn(VENC_CH, &attr) != RK_SUCCESS) {
        fprintf(stderr, "RK_MPI_VENC_CreateChn failed\n");
        return -1;
    }
    VENC_RECV_PIC_PARAM_S recv;
    memset(&recv, 0, sizeof(recv));
    recv.s32RecvPicNum = -1;                    // -1 = принимать кадры без ограничения числа
    if (RK_MPI_VENC_StartRecvFrame(VENC_CH, &recv) != RK_SUCCESS) {
        fprintf(stderr, "RK_MPI_VENC_StartRecvFrame failed\n");
        return -1;
    }
    return 0;
}

/**
 * @brief Остановить и удалить канал кодера.
 */
static void encoder_close(void)
{
    RK_MPI_VENC_StopRecvFrame(VENC_CH);
    RK_MPI_VENC_DestroyChn(VENC_CH);
}

/**
 * @brief Точка входа: камера → кодер → stdout, пока не придёт Ctrl+C / не закроют stdout.
 * @param argc число аргументов
 * @param argv аргументы: `-b <Мбит/с>`, `-n <кадров>`
 * @return 0 — нормальное завершение, 1 — ошибка
 */
int main(int argc, char **argv)
{
    int mbps = 8, max_frames = -1;          // -1 = без ограничения числа кадров
    for (int i = 1; i + 1 < argc; i += 2) {
        if (strcmp(argv[i], "-b") == 0) mbps = atoi(argv[i + 1]);
        if (strcmp(argv[i], "-n") == 0) max_frames = atoi(argv[i + 1]);
    }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, on_signal);     // ПК закрыл соединение — выходим, а не падаем

    // Двоичный видеопоток в терминал выводить бессмысленно (там будет «мусор»).
    if (isatty(STDOUT_FILENO)) {
        fprintf(stderr, "cam2h264: stdout is a terminal, redirect it to a file or ssh\n");
        return 1;
    }
    // Библиотеки rockit и mpp печатают свои сообщения и в stdout, а это испортило бы видео.
    // Поэтому: делаем копию настоящего stdout (dup) только для видео, а дескриптор 1
    // перенаправляем в stderr (dup2) — всё, что напечатают библиотеки, уйдёт туда.
    FILE *out = fdopen(dup(STDOUT_FILENO), "wb");
    dup2(STDERR_FILENO, STDOUT_FILENO);

    if (RK_MPI_SYS_Init() != RK_SUCCESS) { fprintf(stderr, "RK_MPI_SYS_Init failed\n"); return 1; }

    if (camera_open() < 0 || encoder_open(mbps * 1000) < 0) {
        camera_close();
        RK_MPI_SYS_Exit();
        return 1;
    }
    fprintf(stderr, "cam2h264: %dx%d UYVY -> H.264 %d Mbit/s\n", CAM_W, CAM_H, mbps);

    // Сюда кодер кладёт описание готового сжатого кадра (где лежит и какой длины).
    VENC_STREAM_S stream;
    VENC_PACK_S   pack;
    memset(&stream, 0, sizeof(stream));
    stream.pstPack = &pack;

    int    frame = 0, frames_in_sec = 0;    // всего кадров / кадров за текущую секунду
    long   bytes_in_sec = 0;                // байт сжатого видео за текущую секунду
    double t_last = now_sec();

    while (running && (max_frames < 0 || frame < max_frames)) {
        // 1. Забрать у камеры заполненный буфер (ждём, если кадра ещё нет).
        struct v4l2_buffer buf;
        struct v4l2_plane  planes[1];
        memset(&buf, 0, sizeof(buf));
        memset(planes, 0, sizeof(planes));
        buf.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory   = V4L2_MEMORY_DMABUF;
        buf.m.planes = planes;
        buf.length   = 1;
        if (ioctl(fd, VIDIOC_DQBUF, &buf) < 0) {
            if (running) perror("VIDIOC_DQBUF");
            break;
        }

        // 2. Описать кадр для кодера: какой блок памяти, размеры, формат, время съёмки.
        VIDEO_FRAME_INFO_S vframe;
        memset(&vframe, 0, sizeof(vframe));
        vframe.stVFrame.pMbBlk        = blks[buf.index];   // тот самый буфер, куда писала камера
        vframe.stVFrame.u32Width      = CAM_W;
        vframe.stVFrame.u32Height     = CAM_H;
        vframe.stVFrame.u32VirWidth   = CAM_W;
        vframe.stVFrame.u32VirHeight  = CAM_H;
        vframe.stVFrame.enPixelFormat = RK_FMT_YUV422_UYVY;
        vframe.stVFrame.u64PTS        = (RK_U64)(now_sec() * 1e6);    // метка времени, мкс

        // 3. Отдать кадр кодеру и дождаться сжатого результата (таймаут 1000 мс).
        int ret = RK_MPI_VENC_SendFrame(VENC_CH, &vframe, 1000);
        if (ret == RK_SUCCESS)
            ret = RK_MPI_VENC_GetStream(VENC_CH, &stream, 1000);
        // 4. Кодер закончил читать буфер — возвращаем его камере под следующий кадр.
        ioctl(fd, VIDIOC_QBUF, &buf);
        if (ret != RK_SUCCESS) { fprintf(stderr, "encode error 0x%x\n", ret); break; }

        // 5. Записать сжатый кадр в stdout и вернуть его память кодеру.
        void  *data = RK_MPI_MB_Handle2VirAddr(pack.pMbBlk);
        size_t len  = pack.u32Len;
        if (fwrite(data, 1, len, out) != len) running = 0;     // ПК перестал читать
        fflush(out);            // сразу отправить, не копить в буфере stdio
        RK_MPI_VENC_ReleaseStream(VENC_CH, &stream);
        bytes_in_sec += len;

        // Раз в секунду — статистика в stderr.
        frame++;
        frames_in_sec++;
        double t = now_sec();
        if (t - t_last >= 1.0) {
            fprintf(stderr, "frame %d: %.1f fps, %.1f Mbit/s\n", frame,
                    frames_in_sec / (t - t_last), bytes_in_sec * 8 / (t - t_last) / 1e6);
            frames_in_sec = 0;
            bytes_in_sec = 0;
            t_last = t;
        }
    }

    encoder_close();
    camera_close();
    RK_MPI_SYS_Exit();
    fprintf(stderr, "cam2h264: stopped after %d frames\n", frame);
    return 0;
}
