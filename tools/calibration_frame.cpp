/** @file calibration_frame.cpp
 * @brief Выдаёт в stdout полноразмерный кадр яркости или поток кадров (--live) для калибровки на ПК.
 */
#include <cerrno>
#include <cstdio>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <vector>
#include "camera.h"
#include "rk_mpi_sys.h"

/** @brief Пропустить начальные кадры автоэкспозиции и скопировать яркость с учётом шага строки.
 * @param[in] stride Шаг строки камеры в байтах.
 * @param[out] pixels Память вызывающего кода для CAM_W × CAM_H отсчётов.
 * @param count Число экспозиций, последняя попадёт в вывод.
 * @return true после успешного возврата последнего буфера камере.
 */
static bool capture(int stride, unsigned char *pixels, int count)
{
    for (int frame = 0; frame < count; ++frame) {
        int index;
        do { index = camera_wait(1000); } while (index < 0 && errno == EINTR);
        if (index < 0) { perror("camera_wait"); return false; }
        if (frame + 1 == count) {
            const unsigned char *src = camera_ptr(index);
            for (int y = 0; y < CAM_H; ++y)
                for (int x = 0; x < CAM_W; ++x)
                    pixels[y * CAM_W + x] = src[y * stride + 2*x + 1];
        }
        if (camera_put(index) < 0) return false;
    }
    return true;
}

/** @brief Снять один кадр свободной камеры с тем же форматом, что у vo.
 * @param argc Количество аргументов. @param argv Без аргументов — снимок, --live — поток.
 * @return 0 при передаче кадра, 2 когда камера занята другим сеансом, 1 при ошибке.
 */
int main(int argc, char **argv)
{
    bool live = argc == 2 && strcmp(argv[1], "--live") == 0;
    if (argc != 1 && !live) return 1;
    signal(SIGPIPE, SIG_IGN);
    int lock = open(CAMERA_SESSION_LOCK, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock < 0) { perror("open session lock"); return 1; }
    if (flock(lock, LOCK_EX | LOCK_NB) < 0) return errno == EWOULDBLOCK ? 2 : 1;
    // Служебный вывод SDK нельзя смешивать с пикселями.
    FILE *out = fdopen(dup(STDOUT_FILENO), "wb");
    if (!out || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 1;
    if (RK_MPI_SYS_Init() != RK_SUCCESS) return 1;
    std::vector<unsigned char> pixels(CAM_W * CAM_H);
    int stride = camera_open();
    if (stride >= 0) camera_set_mono(1);
    bool ok = stride >= 2*CAM_W;
    int count = 20;
    do {
        if (!ok || !capture(stride, pixels.data(), count)) { ok = false; break; }
        // DMA уже возвращена камере, пока SSH передаёт копию яркости.
        ok = fwrite(pixels.data(), 1, pixels.size(), out) == pixels.size() && fflush(out) == 0;
        count = 5;
    } while (live && ok);
    camera_close();
    RK_MPI_SYS_Exit();
    close(lock);
    return fclose(out) == 0 && ok ? 0 : 1;
}
