/** @file imx290_ae.c
 * @brief Автоматическая экспозиция для двухлинейного IMX290 Waveshare в vo на Luckfox.
 * При захвате драйвер задаёт VMAX и оставляет SHS1 постоянным. Меняем только SHS1.
 */
#include "imx290_ae.h"
#include "../record/flight_codec.h"
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define SENSOR 0x1a ///< Адрес привязанного драйвера IMX290 на шине 4.
#define HOLD 0x3001 ///< Групповое применение регистров.
#define SHS1 0x3020 ///< Три байта начала экспозиции, младший первым.
static int bus = -1; ///< Дескриптор шины на время сеанса камеры.
static int vmax, hmax; ///< Длительность кадра в строках и строки в тактах.
static int actual, brightness; ///< Прочитанная экспозиция в строках и среднее Y.
static double next; ///< Время следующего измерения, с.
static int fault; ///< Ошибка после последней успешной операции.

/** @brief Выполнить сообщения одной транзакцией, исключив перемежение на шине.
 * @param msgs Сообщения I2C. @param n Количество. @return 0 при полном обмене.
 */
static int transfer(struct i2c_msg *msgs, unsigned n)
{
    struct i2c_rdwr_ioctl_data data = {msgs, n};
    int result;
    do { result = ioctl(bus, I2C_RDWR, &data); } while (result < 0 && errno == EINTR);
    if (result == (int)n) return 0;
    if (result >= 0) errno = EIO;
    return -1;
}

/** @brief Прочитать многобайтный регистр сенсора.
 * @param reg Начальный адрес. @param n Число байтов (2 или 3). @return Значение или -1.
 */
static int read_reg(unsigned reg, int n)
{
    unsigned char address[] = {reg >> 8, reg & 255}, bytes[3] = {0};
    struct i2c_msg msgs[] = {{SENSOR, 0, 2, address}, {SENSOR, I2C_M_RD, n, bytes}};
    if (transfer(msgs, 2)) return -1;
    return bytes[0] | (bytes[1] << 8) | (bytes[2] << 16);
}

/** @brief Атомарно применить SHS1 к следующей экспозиции.
 * @param shutter Новое начало экспозиции в строках. @return 0 при успехе.
 */
static int write_shutter(int shutter)
{
    unsigned char hold[] = {HOLD >> 8, HOLD & 255, 1};
    unsigned char value[] = {SHS1 >> 8, SHS1 & 255, shutter & 255, (shutter >> 8) & 255, shutter >> 16};
    unsigned char release[] = {HOLD >> 8, HOLD & 255, 0};
    struct i2c_msg msgs[] = {{SENSOR, 0, sizeof hold, hold}, {SENSOR, 0, sizeof value, value},
                             {SENSOR, 0, sizeof release, release}};
    if (transfer(msgs, 3) == 0) return 0;
    // В том числе при неполном обмене освободить защёлку группы.
    int error = errno;
    transfer(&msgs[2], 1);
    errno = error;
    return -1;
}

/** @brief Выбрать следующий шаг с мёртвой зоной и ограничить скачок между кадрами.
 * @param lines Фактическая выдержка. @param y Средняя яркость. @param limit Максимум строк.
 * @return Новая экспозиция в строках.
 */
static int next_lines(int lines, int y, int limit)
{
    if (y >= 88 && y <= 104) return lines;
    double ratio = 96.0 / (y > 0 ? y : 1);
    if (ratio < 0.5) ratio = 0.5;
    if (ratio > 2.0) ratio = 2.0;
    int value = (int)(lines * ratio + 0.5);
    if (value == lines) value += y < 88 ? 1 : -1;
    if (value < 1) return 1;
    return value > limit ? limit : value;
}

void imx290_ae_update(const unsigned char *y, int width, int height, size_t stride, double t)
{
    if (t < next || width < 32 || height < 18) return;
    next = t + 0.15; // Дать сенсору и очереди захвата показать результат предыдущей записи.
    if (bus < 0) {
        if (access("/sys/bus/i2c/drivers/imx290/4-001a", F_OK)) goto failed;
        bus = open("/dev/i2c-4", O_RDWR | O_CLOEXEC);
        if (bus < 0) goto failed;
        vmax = read_reg(0x3018, 3);
        hmax = read_reg(0x301c, 2);
        if (vmax < 0 || hmax < 0) goto failed;
        if (vmax < 4 || vmax > 0x3ffff || !hmax) { errno = ERANGE; goto failed; }
    }
    int shutter = read_reg(SHS1, 3);
    if (shutter < 0) goto failed;
    if (shutter < 1 || shutter >= vmax - 1) { errno = ERANGE; goto failed; }
    actual = vmax - shutter - 1;
    int sum = 0;
    for (int row = 0; row < 18; ++row) {
        const unsigned char *line = y + stride * ((2*row+1)*height/36);
        for (int col = 0; col < 32; ++col) sum += line[(2*col+1)*width/64];
    }
    brightness = (sum + 288) / 576;
    int target = next_lines(actual, brightness, vmax - 2);
    if (target != actual && write_shutter(vmax - target - 1)) goto failed;
    fault = 0;
    return;

failed:
    if (!fault) perror("vo: IMX290 auto exposure");
    fault = 1;
    if (bus >= 0) close(bus);
    bus = -1;
    next = t + 1;
}

ExposureStatus imx290_ae_snapshot(void)
{
    return (ExposureStatus){actual * (double)hmax / 148500.0, fault ? 0 : actual, brightness};
}

void imx290_ae_report(FILE *out, ExposureStatus sample)
{
    if (sample.lines > 0)
        LOG_ROW(out,Exposure,sample.ms,sample.lines,sample.brightness);
}

void imx290_ae_close(void)
{
    if (bus >= 0) close(bus);
    bus = -1;
    actual = fault = 0;
    next = 0;
}
