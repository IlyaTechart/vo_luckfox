/**
 * @file camera.cpp
 * @brief Реализация захвата кадров: V4L2 (режим DMABUF) + буферы из пула rockit.
 *
 * Как это устроено:
 *  - rockit выделяет NUM_BUFS блоков памяти DMA (RK_MPI_MB_CreatePool);
 *  - каждый блок имеет dma-buf дескриптор — «номер» памяти, понятный ядру Linux;
 *  - эти дескрипторы мы отдаём камере (V4L2_MEMORY_DMABUF), и она пишет кадры прямо туда;
 *  - процессор читает те же блоки по обычному указателю (RK_MPI_MB_Handle2VirAddr).
 *
 * Тот же приём используется в cam2h264.cpp, только там кадры читает кодер, а здесь — процессор.
 */
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include <linux/i2c-dev.h>
#include "rk_mpi_sys.h"
#include "rk_mpi_mb.h"
#include "camera.h"

#define DEV_NAME "/dev/video0"  ///< устройство камеры (драйвер rkcif)
#define NUM_BUFS 10             ///< Верхняя граница очереди DMA камеры при записи с ФК.
#define MIN_BUFS 4              ///< Штатная глубина для просмотра и других режимов.
#define I2C_DEV  "/dev/i2c-4"   ///< шина I2C, на которой сидит модуль камеры
#define I2C_ADDR 0x3b           ///< адрес модуля VEYE на шине
#define REG_DAYNIGHT 0x0002     ///< регистр режима день/ночь модуля VEYE (адрес 16-битный)

static MB_POOL pool = MB_INVALID_POOLID;    ///< пул памяти rockit под кадры
static MB_BLK  blks[NUM_BUFS];              ///< буферы кадров (камера пишет, процессор читает)
static int     fd = -1;                     ///< дескриптор /dev/video0 (-1 — не открыт)
static unsigned sequences[NUM_BUFS]; ///< Счётчик V4L2 для обнаружения пропусков драйвера.
static double  stamps[NUM_BUFS];            ///< время съёмки кадра в каждом буфере, секунды

int camera_profile_ready(const char *model)
{
    const char *driver = strcmp(model, "imx290") == 0
        ? "/sys/bus/i2c/drivers/imx290/4-001a"
        : "/sys/bus/i2c/drivers/veyecam2m/4-003b";
    if (access(driver, F_OK) == 0) return 1;
    fprintf(stderr, "Camera %s unavailable (%s). Check CSI and reboot after changing -camera.\n", model, driver);
    return 0;
}

/** @brief Подготовить очередь захвата. @param buffered Расширенная очередь.
 * @return Шаг строки либо -1. Частичную инициализацию откатывает camera_open. */
static int open_capture(bool buffered)
{
    const bool raw = access("/sys/bus/i2c/drivers/imx290/4-001a", F_OK) == 0;
    const char *device = raw ? "/dev/v4l/by-path/platform-rkisp-vir0-video-index1" : DEV_NAME;
    fd = open(device, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) { perror(device); return -1; }

    // Формат кадра: UYVY 1920×1080. Драйвер rkcif понимает только «многоплоскостной»
    // вариант API (MPLANE), поэтому везде V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE.
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width       = CAM_W;
    fmt.fmt.pix_mp.height      = CAM_H;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_UYVY;
    fmt.fmt.pix_mp.field       = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes  = 1;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) { perror("VIDIOC_S_FMT"); return -1; }
    if (fmt.fmt.pix_mp.width != CAM_W || fmt.fmt.pix_mp.height != CAM_H ||
        fmt.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_UYVY || fmt.fmt.pix_mp.num_planes != 1 ||
        fmt.fmt.pix_mp.plane_fmt[0].bytesperline < CAM_W * 2) {
        fprintf(stderr, "%s: expected single-plane UYVY %dx%d, got %ux%u fourcc %#x\n",
                device, CAM_W, CAM_H, fmt.fmt.pix_mp.width, fmt.fmt.pix_mp.height, fmt.fmt.pix_mp.pixelformat);
        return -1;
    }
    int stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    // rkcif требует буфер на высоту, округлённую вверх до кратной 16 (1088 строк),
    // иначе VIDIOC_QBUF вернёт EINVAL.
    unsigned size = stride * ((CAM_H + 15) & ~15);

    // Пул памяти DMA. CACHED — процессор читает через кэш (быстро), но тогда перед
    // каждым чтением кэш надо обновлять (см. camera_get).
    MB_POOL_CONFIG_S pc;
    memset(&pc, 0, sizeof(pc));
    pc.u64MBSize   = size < fmt.fmt.pix_mp.plane_fmt[0].sizeimage ? fmt.fmt.pix_mp.plane_fmt[0].sizeimage : size;
    size = pc.u64MBSize;
    pc.u32MBCnt    = buffered ? NUM_BUFS : MIN_BUFS;
    pc.enAllocType = MB_ALLOC_TYPE_DMA;
    pc.enRemapMode = MB_REMAP_MODE_CACHED;
    pool = RK_MPI_MB_CreatePool(&pc);
    if (pool == MB_INVALID_POOLID && buffered) {
        pc.u32MBCnt = MIN_BUFS;
        pool = RK_MPI_MB_CreatePool(&pc);
    }
    if (pool == MB_INVALID_POOLID) { fprintf(stderr, "RK_MPI_MB_CreatePool failed\n"); return -1; }

    // Драйверу камеры говорим: буферы будут чужие (DMABUF), свои выделять не нужно.
    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count  = pc.u32MBCnt;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_DMABUF;
    if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("VIDIOC_REQBUFS"); return -1; }

    unsigned allocated = 0;
    while (allocated < req.count && allocated < pc.u32MBCnt) {
        blks[allocated] = RK_MPI_MB_GetMB(pool, size, RK_FALSE);
        if (!blks[allocated]) break;
        if (camera_put(allocated) < 0) return -1;
        ++allocated;
    }
    fprintf(stderr, "camera: %u capture buffers\n", allocated);
    if (allocated < MIN_BUFS) return -1;

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) { perror("VIDIOC_STREAMON"); return -1; }
    return stride;
}

int camera_open(bool buffered)
{
    if (fd >= 0 || pool != MB_INVALID_POOLID) { errno = EBUSY; return -1; }
    int stride = open_capture(buffered);
    if (stride < 0) {
        int err = errno;
        camera_close();
        errno = err;
    }
    return stride;
}

int camera_wait(int timeout_ms)
{
    pollfd camera = {fd, POLLIN, 0};
    int ready = poll(&camera, 1, timeout_ms);
    if (ready < 0) return -1;
    if (ready == 0) { errno = EAGAIN; return -1; }
    if (!(camera.revents & POLLIN)) { errno = EIO; return -1; }

    // VIDIOC_DQBUF: забрать у камеры заполненный буфер. Если кадра ещё нет — ждём.
    struct v4l2_buffer buf;
    struct v4l2_plane  planes[1];
    memset(&buf, 0, sizeof(buf));
    memset(planes, 0, sizeof(planes));
    buf.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory   = V4L2_MEMORY_DMABUF;
    buf.m.planes = planes;
    buf.length   = 1;
    if (ioctl(fd, VIDIOC_DQBUF, &buf) < 0) return -1;
    // Драйвер ставит каждому кадру метку времени (монотонные часы) — когда кадр был снят.
    // По ней считаем точное время между кадрами, даже если какой-то кадр пропал.
    if (buf.index >= NUM_BUFS || !blks[buf.index]) { errno = EIO; return -1; }
    sequences[buf.index] = buf.sequence;
    stamps[buf.index] = buf.timestamp.tv_sec + buf.timestamp.tv_usec * 1e-6;
    return buf.index;
}

const unsigned char *camera_ptr(int index)
{
    // Камера писала в память мимо кэша процессора. В кэше могли остаться старые данные
    // этого буфера, поэтому обновляем кэш (RK_TRUE = «дальше процессор будет читать»).
    RK_MPI_SYS_MmzFlushCache(blks[index], RK_TRUE);
    return (const unsigned char *)RK_MPI_MB_Handle2VirAddr(blks[index]);
}

unsigned camera_sequence(int index) { return sequences[index]; }

double camera_time(int index)
{
    return stamps[index];
}

int camera_fd(int index)
{
    return RK_MPI_MB_Handle2Fd(blks[index]);
}

int camera_put(int index)
{
    if ((unsigned)index >= NUM_BUFS || !blks[index]) { errno = EINVAL; return -1; }
    // VIDIOC_QBUF: отдать буфер камере (её dma-buf дескриптор и размер).
    struct v4l2_buffer buf;
    struct v4l2_plane  planes[1];
    memset(&buf, 0, sizeof(buf));
    memset(planes, 0, sizeof(planes));
    buf.type     = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory   = V4L2_MEMORY_DMABUF;
    buf.index    = index;
    buf.m.planes = planes;
    buf.length   = 1;
    planes[0].m.fd   = RK_MPI_MB_Handle2Fd(blks[index]);
    planes[0].length = RK_MPI_MB_GetSize(blks[index]);
    int result;
    do {
        result = ioctl(fd, VIDIOC_QBUF, &buf);
    } while (result < 0 && errno == EINTR);
    if (result < 0) perror("VIDIOC_QBUF");
    return result;
}

int camera_set_mono(int mono)
{
    if (access("/sys/bus/i2c/drivers/imx290/4-001a", F_OK) == 0) { errno = ENOTSUP; return -1; }
    // /dev/i2c-4 — шина I2C как файл. Адрес 0x3b уже «занят» драйвером камеры, поэтому
    // I2C_SLAVE_FORCE: писать мимо драйвера (он сам этот регистр не трогает).
    int f = open(I2C_DEV, O_RDWR | O_CLOEXEC);
    if (f < 0) { perror(I2C_DEV); return -1; }
    unsigned char msg[3] = { REG_DAYNIGHT >> 8, REG_DAYNIGHT & 0xff, (unsigned char)(mono ? 0xFE : 0xFF) };
    int ok = ioctl(f, I2C_SLAVE_FORCE, I2C_ADDR) == 0 && write(f, msg, 3) == 3;
    close(f);
    if (!ok) { fprintf(stderr, "camera_set_mono: I2C write failed\n"); return -1; }
    return 0;
}

void camera_close(void)
{
    if (fd >= 0) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        ioctl(fd, VIDIOC_STREAMOFF, &type);
        close(fd);
        fd = -1;
    }
    for (int i = 0; i < NUM_BUFS; i++)
        if (blks[i]) { RK_MPI_MB_ReleaseMB(blks[i]); blks[i] = NULL; }
    if (pool != MB_INVALID_POOLID) { RK_MPI_MB_DestroyPool(pool); pool = MB_INVALID_POOLID; }
}
