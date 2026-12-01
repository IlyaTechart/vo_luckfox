/** @file bench.cpp
 * @brief Автономный тест карты ZNCC на Luckfox. Аргументы: модель и файл пар Y 320×180. */
#include "rknn_api.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <opencv2/imgproc.hpp>

/** @brief Проверить результат вызова RKNN. @param rc Код SDK. */
static void check(int rc)
{
    if (rc < 0) {
        fprintf(stderr, "RKNN error %d\n", rc);
        exit(2);
    }
}
/** @brief Прочитать монотонное время. @return Миллисекунды. */
static double now()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

/** @brief Буфер NPU в родной раскладке. */
struct Tensor {
    rknn_tensor_attr attr{}; ///< Размеры, шаг и квантование.
    rknn_tensor_mem *mem{};  ///< Память, выделенная SDK.
};

/** @brief Выделить и привязать буфер NPU.
 * @param ctx Модель. @param index Номер входа или выхода. @param output Признак выхода.
 * @return Буфер с проверенной раскладкой. */
static Tensor bind_tensor(rknn_context ctx, int index, bool output)
{
    Tensor t;
    t.attr.index = index;
    check(rknn_query(ctx, output ? RKNN_QUERY_NATIVE_OUTPUT_ATTR : RKNN_QUERY_NATIVE_INPUT_ATTR,
                     &t.attr, sizeof(t.attr)));
    if (t.attr.type != RKNN_TENSOR_INT8 ||
        (output ? t.attr.fmt != RKNN_TENSOR_NC1HWC2 : t.attr.fmt != RKNN_TENSOR_NHWC))
        exit(3);
    t.mem = rknn_create_mem(ctx, t.attr.size_with_stride);
    if (!t.mem)
        exit(4);
    t.attr.pass_through = 1; // Байты уже квантованы в родной формат входа.
    check(rknn_set_io_mem(ctx, t.mem, &t.attr));
    return t;
}

/** @brief Квантовать центрированную яркость, сохранив контраст.
 * @param src Изображение. @param a Квантование входа. @param gain Масштаб обратного преобразования.
 * @return Матрица байтов в формате модели. */
static cv::Mat quantize(const cv::Mat &src, const rknn_tensor_attr &a, double &gain)
{
    double avg = cv::mean(src)[0], lo, hi;
    cv::minMaxLoc(src, &lo, &hi);
    gain = std::max({1., hi - avg, avg - lo});
    cv::Mat q;
    src.convertTo(q, CV_8S, 1 / (gain * a.scale), a.zp - avg / (gain * a.scale));
    return q;
}

/** @brief Получить сумму прямоугольника через интегральное изображение.
 * @param im Интегральное изображение. @param x Столбец. @param y Строка.
 * @return Сумма окна 160×90. */
static double window(const cv::Mat &im, int x, int y)
{
    const double *top = im.ptr<double>(y), *bottom = im.ptr<double>(y + 90);
    return bottom[x + 160] - bottom[x] - top[x + 160] + top[x];
}

/** @brief Применить пороги трекера к полной карте.
 * @param map Карта ZNCC. @param point Положение лучшего совпадения.
 * @param gray Кадр. @param sigma Контраст шаблона. */
static void quality(const cv::Mat &map, cv::Point point, const cv::Mat &gray, double sigma)
{
    cv::Mat mask(map.size(), CV_8U, cv::Scalar(255));
    mask(cv::Rect(point.x - 2, point.y - 2, 5, 5) & cv::Rect({}, map.size())).setTo(0);
    double second;
    cv::minMaxLoc(map, nullptr, &second, nullptr, nullptr, mask);
    const double peak = map.at<float>(point);
    cv::Scalar mean, dev;
    cv::meanStdDev(gray(cv::Rect(point, cv::Size(160, 90))), mean, dev);
    bool ok = peak >= 0.70 && peak - second >= 0.035 && sigma >= 2 && dev[0] >= 2 && point.x > 0 &&
              point.y > 0 && point.x + 1 < map.cols && point.y + 1 < map.rows;
    printf(",%.6f,%d", peak - second, ok);
}

/** @brief Сравнить полные карты на каждой паре и вывести время.
 * @param argc Число аргументов. @param argv Модель и пары. @return Код проверки. */
int main(int argc, char **argv)
{
    if (argc != 3)
        return 1;
    cv::setNumThreads(1);
    rknn_context ctx = 0;
    check(rknn_init(&ctx, argv[1], 0, 0, nullptr));
    Tensor a = bind_tensor(ctx, 0, false), b = bind_tensor(ctx, 1, false),
           o = bind_tensor(ctx, 0, true);
    if (a.attr.w_stride != 160 || b.attr.w_stride != 160 || a.attr.dims[1] != 720 ||
        b.attr.dims[1] != 720 || o.attr.dims[2] != 144 || o.attr.dims[3] != 20 ||
        o.attr.dims[4] != 16)
        return 5;
    FILE *f = fopen(argv[2], "rb");
    if (!f)
        return 6;
    cv::Mat gray(180, 320, CV_8U), templ(90, 160, CV_8U);
    printf("pair,cpu_x,cpu_y,npu_x,npu_y,cpu_score,npu_score,map_rmse,max_abs,cpu_ms,hybrid_ms,run_"
           "ms,cpu_gap,cpu_ok,npu_gap,npu_ok\n");
    int id = 0;
    while (fread(gray.data, gray.total(), 1, f) == 1) {
        if (fread(templ.data, templ.total(), 1, f) != 1)
            return 7;
        cv::Mat cpu;
        double t = now();
        cv::matchTemplate(gray, templ, cpu, cv::TM_CCOEFF_NORMED);
        double cpu_ms = now() - t;
        t = now();
        double ga, gb;
        cv::Mat qa = quantize(gray, a.attr, ga), qb = quantize(templ, b.attr, gb);
        cv::Mat sum, sqsum;
        cv::integral(gray, sum, sqsum, CV_64F, CV_64F);
        cv::Scalar mean, sd;
        cv::meanStdDev(templ, mean, sd);
        for (int j = 0; j < 8; j++)
            memcpy((char *)b.mem->virt_addr + j * 14400, qb.data, 14400);
        cv::Mat scores(91, 161, CV_32F);
        double run_ms = 0;
        for (int first = 0; first < 91 * 161; first += 8) {
            const int count = std::min(8, 91 * 161 - first);
            for (int j = 0; j < count; j++) {
                int x = (first + j) % 161, y = (first + j) / 161;
                for (int k = 0; k < 90; k++)
                    memcpy((char *)a.mem->virt_addr + (j * 90 + k) * 160, qa.ptr(y + k) + x, 160);
            }
            double t_run = now();
            check(rknn_run(ctx, nullptr));
            run_ms += now() - t_run;
            for (int j = 0; j < count; j++) {
                int x = (first + j) % 161, y = (first + j) / 161;
                int accum = 0;
                for (int k = 0; k < 360; k++) {
                    int row = j * 18 + k / 20, col = k % 20;
                    accum += ((int8_t *)o.mem->virt_addr)[(row * o.attr.w_stride + col) * 16] -
                             o.attr.zp;
                }
                double avg = window(sum, x, y) / 14400.;
                double dev = std::sqrt(std::max(0., window(sqsum, x, y) / 14400. - avg * avg));
                scores.at<float>(y, x) = dev > 0 && sd[0] > 0
                                             ? accum * o.attr.scale * ga * gb / (360 * sd[0] * dev)
                                             : 0.;
            }
        }
        double elapsed = now() - t, m1, m2;
        cv::Point p1, p2;
        cv::minMaxLoc(cpu, nullptr, &m1, nullptr, &p1);
        cv::minMaxLoc(scores, nullptr, &m2, nullptr, &p2);
        printf("%d,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f", id++, p1.x, p1.y, p2.x, p2.y,
               m1, m2, cv::norm(cpu, scores, cv::NORM_L2) / sqrt(scores.total()),
               cv::norm(cpu, scores, cv::NORM_INF), cpu_ms, elapsed, run_ms);
        quality(cpu, p1, gray, sd[0]);
        quality(scores, p2, gray, sd[0]);
        puts("");
        fflush(stdout);
    }
    for (auto buf : {a, b, o})
        rknn_destroy_mem(ctx, buf.mem);
    rknn_destroy(ctx);
    return ferror(f) != 0;
}
