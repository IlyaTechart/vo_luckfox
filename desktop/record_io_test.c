/** @file record_io_test.c
 * @brief Проверяет очередь записи с задержанным потребителем и ошибкой диска. Запуск через CTest record_io.
 */
#define _GNU_SOURCE
#include "../src/app/record_io.h"
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <string.h>

/** @brief Завершает тест с указанием нарушенного условия. @param expr Условие. */
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "line %d: %s (%s)\n", __LINE__, #expr, strerror(errno)); return 1; } } while (0)

/** @brief Проверить порядок блоков, полный сброс, границу памяти и ошибку записи.
 * @return 0 при успехе. */
int main(void)
{
    char dir[] = "/tmp/vo-record-test.XXXXXX";
    CHECK(mkdtemp(dir) && chdir(dir) == 0);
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
