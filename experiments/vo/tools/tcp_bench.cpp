/**
 * @file tcp_bench.cpp
 * @brief Замер приёма кадров по сети на плате: сколько кадров в секунду проходит и сколько это стоит процессору.
 *
 * Зачем: идея — рисовать синтетический пролёт на ноутбуке, а кадры гнать на плату (по USB-сети) и считать
 * одометрию там. Программа слушает TCP-порт, принимает кадры фиксированного размера (без шифрования,
 * в отличие от ssh) и раз в секунду печатает: кадров/с, Мбит/с и загрузку процессора этим процессом.
 * Отправитель — tools/tcp_send.py на ПК.
 *
 * Запуск на плате: ./tcp_bench [порт] [ширина] [высота]   (по умолчанию 9000 960 540)
 * Остановка: отправитель закрыл соединение (или Ctrl+C).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/resource.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <vector>

/**
 * @brief Монотонное время, с.
 */
static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/**
 * @brief Процессорное время этого процесса (пользователь + ядро), с.
 */
static double cpu_sec(void)
{
    struct rusage ru;
    getrusage(RUSAGE_SELF, &ru);
    return ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec + ru.ru_stime.tv_usec * 1e-6;
}

/**
 * @brief Принять ровно n байт (recv может отдавать данные кусками).
 * @return 0 — приняты, -1 — соединение закрыто или ошибка
 */
static int recv_all(int fd, unsigned char *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, buf + got, n - got, 0);
        if (r <= 0) return -1;
        got += r;
    }
    return 0;
}

/**
 * @brief Точка входа: ждать отправителя, принимать кадры, печатать скорость раз в секунду.
 * @param argc число аргументов
 * @param argv [порт] [ширина] [высота]
 * @return 0 — успех, 1 — ошибка
 */
int main(int argc, char **argv)
{
    int port = argc > 1 ? atoi(argv[1]) : 9000;
    int w = argc > 2 ? atoi(argv[2]) : 960, h = argc > 3 ? atoi(argv[3]) : 540;
    size_t frame = (size_t)w * h;

    int ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (bind(ls, (struct sockaddr *)&a, sizeof(a)) < 0 || listen(ls, 1) < 0) { perror("bind/listen"); return 1; }
    printf("tcp_bench: waiting on port %d for %dx%d frames (%zu bytes)\n", port, w, h, frame);
    fflush(stdout);
    int fd = accept(ls, NULL, NULL);
    if (fd < 0) { perror("accept"); return 1; }
    int rcv = 4 << 20;                       // большой буфер приёма — меньше простоев
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv));

    std::vector<unsigned char> buf(frame);
    double t0 = now_sec(), c0 = cpu_sec(), t_all = t0;
    int n = 0, total = 0;
    while (recv_all(fd, buf.data(), frame) == 0) {
        n++;
        total++;
        double t = now_sec();
        if (t - t0 >= 1.0) {
            double c = cpu_sec();
            printf("%5.1f fps  %6.1f Mbit/s  CPU %4.1f %%\n", n / (t - t0), n * frame * 8 / (t - t0) / 1e6,
                   100 * (c - c0) / (t - t0));
            fflush(stdout);
            n = 0;
            t0 = t;
            c0 = c;
        }
    }
    printf("tcp_bench: %d frames in %.1f s\n", total, now_sec() - t_all);
    close(fd);
    close(ls);
    return 0;
}
