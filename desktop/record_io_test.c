/** @file record_io_test.c
 * @brief Проверяет очередь записи с задержанным потребителем и ошибкой диска. Запуск через CTest record_io.
 */
#define _GNU_SOURCE
#include "../src/record/record_io.h"
#include "../src/record/record_ipc.h"
#include <sys/socket.h>
#include <sys/uio.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <string.h>

/** @brief Завершает тест с указанием нарушенного условия. @param expr Условие. */
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "line %d: %s (%s)\n", __LINE__, #expr, strerror(errno)); return 1; } } while (0)

static unsigned injections; ///< Число воспроизведённых сбоев первого writev до join.

/** @brief Вызвать настоящий writev через компоновщик теста.
 * @param fd Файл. @param v Фрагменты. @param n Число фрагментов. @return Число байт или -1. */
ssize_t __real_writev(int fd, const struct iovec *v, int n);

/** @brief Один раз прервать writev и один раз записать лишь начало второго фрагмента.
 * @param fd Файл. @param v Фрагменты. @param n Число фрагментов. @return Число байт или -1. */
ssize_t __wrap_writev(int fd, const struct iovec *v, int n)
{
    if (!injections) {
        ++injections;
        errno = EINTR;
        return -1;
    }
    if (injections == 1 && n > 1 && v[1].iov_len > 7) {
        struct iovec short_write[2] = {v[0], v[1]};
        short_write[1].iov_len = 7;
        ++injections;
        return __real_writev(fd, short_write, 2);
    }
    return __real_writev(fd, v, n);
}

typedef struct {
    FILE *out;     ///< Производитель пишет в свой файл через общее кольцо.
    int reader;    ///< Читающий конец FIFO для побайтовой проверки.
    unsigned seed; ///< Разные последовательности для обнаружения наложившихся записей.
    int ok;        ///< Результат после join.
} PipeTest;

/** @brief Проверить блоки разной длины при одновременной публикации в два файла.
 * @param arg Оба конца одного FIFO. @return NULL после завершения проверки. */
static void *check_wrapped_blocks(void *arg)
{
    PipeTest *p = arg;
    unsigned char sent[65521], received[4096];
    for (unsigned i = 0; i < sizeof(sent); i++)
        sent[i] = (unsigned char)(i * p->seed + i / 137);
    for (unsigned i = 0; i < 180; i++) {
        size_t len = sizeof(sent) - (i * p->seed) % 1021;
        sent[0] = (unsigned char)i;
        if (fwrite(sent, 1, len, p->out) != len) return NULL;
        // Проверяем каждый блок до отправки следующего. Тест не зависит от скорости диска.
        size_t pos = 0;
        while (pos < len) {
            size_t chunk = len - pos < sizeof(received) ? len - pos : sizeof(received);
            ssize_t n = read(p->reader, received, chunk);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0 || memcmp(received, sent + pos, (size_t)n)) return NULL;
            pos += (size_t)n;
        }
    }
    p->ok = 1;
    return NULL;
}

/** @brief Сверить видеопакеты, индексы и порции, перешедшие через границу области.
 * @return 0 при прохождении проверок. */
static int check_batches(void)
{
    unsigned char data[65536], readback[65536];
    CHECK(record_start_mode(".", 0, 0) < 0 && errno == EINVAL);
    CHECK(record_start_mode(".", 2000, 5000) == 0);
    FILE *video = record_open("video", "wb");
    FILE *index = record_open("index", "w");
    CHECK(video && index && fputs("header\n", index) >= 0);
    CHECK(!record_bind_video(video, index));
    for (int i = 0; i < 170; ++i) {
        char row[32];
        int len = snprintf(row, sizeof(row), "%d\n", i);
        memset(data, i, sizeof(data));
        CHECK(record_video(data, sizeof(data), row, len) == 1);
        // Писатель получает время для выгрузки даже на нагруженном CI.
        if (i % 40 == 0) usleep(30000);
    }
    CHECK(record_finish() == 0);
    CHECK(injections == 2);
    video = fopen("video", "rb");
    index = fopen("index", "r");
    char line[32];
    CHECK(video && index && fgets(line, sizeof(line), index) && !strcmp(line,"header\n"));
    for (int i = 0; i < 170; ++i) {
        int num;
        memset(data, i, sizeof(data));
        CHECK(fread(readback, 1, sizeof(data), video) == sizeof(data));
        CHECK(!memcmp(readback, data, sizeof(data)));
        CHECK(fscanf(index, "%d", &num) == 1 && num == i);
    }
    CHECK(fgetc(video) == EOF && fgetc(index) == '\n' && fgetc(index) == EOF);
    fclose(video);
    fclose(index);
    CHECK(record_start_mode(".", 1000, 2000) == 0);
    video = record_open("/dev/full", "wb");
    index = record_open("index", "w");
    CHECK(video && index && !record_bind_video(video, index));
    CHECK(record_video(data, 100, "1\n", 2) == 1);
    CHECK(record_finish() < 0 && errno == ENOSPC);
    struct stat st;
    CHECK(!stat("index", &st) && !st.st_size);

    return 0;
}

/** @brief При заторе проверить резерв журнала и целостность пары данных с индексом.
 * @param batch Период порции или 0 для кольца. @return Код проверки. */
static int check_video_backlog(unsigned batch)
{
    unsigned char data[65536] = {1}, readback[65536];
    CHECK(mkfifo("blocked", 0600) == 0);
    int reader = open("blocked", O_RDONLY | O_NONBLOCK);
    CHECK(reader >= 0 && !record_start_mode(".", batch, 60000));
    FILE *video = record_open("blocked", "wb");
    FILE *index = record_open("index", "w");
    CHECK(video && index && !record_bind_video(video, index));
    int total = 0;
    while (total < 160 && record_video(data, sizeof(data), "x", 1) == 1) ++total;
    CHECK(total > 64 && total < 128 && !record_error());
    CHECK(record_video(data, sizeof(data), "!", 1) == RECORD_VIDEO_DROPPED);
    CHECK(fputc('T', index) == 'T' && !fflush(index) && !record_error());
    CHECK(!fcntl(reader, F_SETFL, 0));
    // Дочитываем очередь и проверяем, что новый пакет можно записать без перезапуска.
    size_t left = (size_t)total * sizeof(data);
    while (left) {
        ssize_t n = read(reader, readback, sizeof(readback));
        CHECK(n > 0 && (size_t)n <= left);
        left -= (size_t)n;
    }
    CHECK(record_video(data, 1, "y", 1) == 1);
    CHECK(!record_finish());
    CHECK(read(reader, readback, 1) == 1 && readback[0] == data[0]);
    close(reader);
    index = fopen("index", "r");
    CHECK(index);
    for (int i = 0; i < total; ++i) CHECK(fgetc(index) == 'x');
    CHECK(fgetc(index) == 'T' && fgetc(index) == 'y' && fgetc(index) == EOF);
    CHECK(!fclose(index) && !unlink("blocked"));
    return 0;
}

/** @brief Проверить два запуска, единственный заголовок, обрыв канала и нехватку места в сокете.
 * @return 0 при успехе. */
static int check_links(void)
{
    CHECK(!record_start_mode(".", 5000, 5000) && !record_links_start("."));
    for (int i = 1; i <= 2; ++i) {
        CHECK(!record_client_begin(dup(record_sender(REC_FC))));
        FILE *f = record_client_open(REC_MAV);
        CHECK(f && fputs("t,", f) >= 0 && !fflush(f));
        CHECK(fprintf(f, "msg\n%d,GPS\n", i) > 0 && !fclose(f));
        CHECK(!record_client_end(0));
    }
    // Копия fd у зависшей службы не должна мешать дочитать уже принятый журнал.
    int held = dup(record_sender(REC_FC));
    CHECK(held >= 0);
    record_links_stop();
    CHECK(!close(held) && !record_finish());
    FILE *f = fopen("mav.csv", "r");
    char data[64] = {0};
    const char expected[] = "t,msg\n1,GPS\n2,GPS\n";
    CHECK(f && fread(data, 1, sizeof(data), f) == sizeof(expected) - 1);
    CHECK(!strcmp(data, expected) && !fclose(f) && !unlink("mav.csv"));

    CHECK(!record_start(".") && !record_links_start("."));
    int fd = dup(record_sender(REC_RF));
    CHECK(!record_client_begin(fd) && !close(fd));
    record_links_stop();
    CHECK(record_finish() < 0 && errno == EPIPE);

    // Получатель не читает. После исчерпания буфера ожидаем ошибку вместо ожидания.
    int pair[2], cap = 8192;
    CHECK(!socketpair(AF_UNIX, SOCK_SEQPACKET, 0, pair));
    CHECK(!setsockopt(pair[1], SOL_SOCKET, SO_SNDBUF, &cap, sizeof(cap)));
    CHECK(!record_client_begin(pair[1]));
    f = record_client_open(REC_RANGE);
    CHECK(f);
    char block[4096] = {0};
    for (int i = 0; i < 256 && !ferror(f); ++i) {
        fwrite(block, 1, sizeof(block), f);
        fflush(f);
    }
    CHECK(ferror(f));
    fclose(f);
    CHECK(record_client_end(0) < 0 && !close(pair[0]));
    return 0;
}

/** @brief Сверить каждый блок двух потоков в кольце и при частых сменах областей.
 * @param batch Период закрытия области, мс. @return 0 при успехе. */
static int check_concurrent(unsigned batch)
{
    // Вместе производители делают более двух оборотов кольца, включая блоки на стыке.
    CHECK(!record_start_mode(".", batch, 1000));
    const char *paths[] = {"pipe_a", "pipe_b"};
    PipeTest pipes[2] = {0};
    pthread_t threads[2];
    for (unsigned i = 0; i < 2; i++) {
        CHECK(mkfifo(paths[i], 0600) == 0);
        pipes[i].reader = open(paths[i], O_RDONLY | O_NONBLOCK);
        CHECK(pipes[i].reader >= 0);
        pipes[i].out = record_open(paths[i], "wb");
        CHECK(pipes[i].out && setvbuf(pipes[i].out, NULL, _IONBF, 0) == 0);
        CHECK(fcntl(pipes[i].reader, F_SETFL, 0) == 0);
        pipes[i].seed = i ? 31 : 17;
    }
    for (unsigned i = 0; i < 2; i++)
        CHECK(pthread_create(&threads[i], NULL, check_wrapped_blocks, &pipes[i]) == 0);
    for (unsigned i = 0; i < 2; i++)
        CHECK(pthread_join(threads[i], NULL) == 0 && pipes[i].ok);
    CHECK(record_finish() == 0);
    for (unsigned i = 0; i < 2; i++) {
        close(pipes[i].reader);
        CHECK(unlink(paths[i]) == 0);
    }

    return 0;
}

/** @brief Проверить порядок блоков, полный сброс, границу памяти и ошибку записи.
 * @return 0 при успехе. */
int main(void)
{
    char dir[] = "/tmp/vo-record-test.XXXXXX";
    CHECK(mkdtemp(dir) && chdir(dir) == 0);
    CHECK(!check_batches());
    CHECK(!check_video_backlog(100) && !check_video_backlog(0));
    CHECK(!check_links());
    CHECK(record_start(".") == 0);
    FILE *video = record_open("video", "wb");
    FILE *index = record_open("index", "w");
    CHECK(video && index);
    for (uint32_t i = 0; i < 8000; ++i) {
        CHECK(fwrite(&i, sizeof(i), 1, video) == 1);
        CHECK(fflush(video) == 0 && fprintf(index, "%u\n", i) > 0);
    }
    CHECK(fclose(video) == 0 && record_finish() == 0);
    video = fopen("video", "rb");
    index = fopen("index", "r");
    CHECK(video && index);
    for (uint32_t i = 0; i < 8000; ++i) {
        uint32_t n, row;
        CHECK(fread(&n, sizeof(n), 1, video) == 1 && fscanf(index, "%u", &row) == 1);
        CHECK(n == i && row == i);
    }
    CHECK(fgetc(video) == EOF && fgetc(index) == '\n' && fgetc(index) == EOF);
    fclose(video);
    fclose(index);

    CHECK(!check_concurrent(0) && !check_concurrent(1));

    // Заблокировать только писателя, оставив читатель FIFO открытым. Производитель должен получить ENOBUFS.
    CHECK(mkfifo("slow", 0600) == 0);
    int reader = open("slow", O_RDONLY | O_NONBLOCK);
    CHECK(reader >= 0 && record_start(".") == 0);
    FILE *slow = record_open("slow", "wb");
    CHECK(slow && setvbuf(slow, NULL, _IONBF, 0) == 0);
    char payload[65536] = {0};
    unsigned accepted = 0;
    while (accepted < 256 && fwrite(payload, 1, sizeof(payload), slow) == sizeof(payload))
        accepted++;
    CHECK(accepted > 0 && accepted < 256 && record_error() == ENOBUFS);
    CHECK(fcntl(reader, F_SETFL, 0) == 0);
    size_t drained = 0;
    while (drained < accepted * sizeof(payload)) {
        ssize_t n = read(reader, payload, sizeof(payload));
        CHECK(n > 0);
        drained += n;
    }
    CHECK(record_finish() < 0 && errno == ENOBUFS);
    close(reader);

    CHECK(record_start(".") == 0);
    FILE *full = record_open("/dev/full", "wb");
    CHECK(full && fputc('X', full) == 'X');
    CHECK(record_finish() < 0 && errno == ENOSPC);
    CHECK(unlink("slow") == 0 && unlink("index") == 0 && unlink("video") == 0);
    CHECK(chdir("/") == 0 && rmdir(dir) == 0);
    return 0;
}
