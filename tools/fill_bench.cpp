/**
 * @file fill_bench.cpp
 * @brief Замер скорости поиска точек (feature_grid) на плате: сколько стоит каждая часть.
 *
 * Зачем: в vo поиск новых точек (`fill`) занимает 8–11 мс на кадр — больше, чем ожидалось для
 * 3 маленьких ячеек. Программа берёт один кадр с камеры (сырой UYVY из файла), достаёт яркость и:
 *  1. гоняет features_fill() целиком (все 50 ячеек сетки) при разной ширине копии detect_w;
 *  2. отдельно замеряет каждую операцию над одной ячейкой (уменьшение, собственные числа,
 *     маска бликов, cornerSubPix);
 *  3. всё это — с числом потоков OpenCV по умолчанию и с одним потоком (у платы одно ядро:
 *     лишние потоки OpenCV только переключаются друг с другом).
 *
 * Запуск на плате:
 *   v4l2-ctl -d /dev/video0 --set-fmt-video=width=1920,height=1080,pixelformat=UYVY \
 *            --stream-mmap=4 --stream-skip=10 --stream-count=1 --stream-to=/userdata/frame.uyvy
 *   ./fill_bench /userdata/frame.uyvy
 */
#include <stdio.h>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "feature_grid.h"

#define W 1920      ///< ширина кадра
#define H 1080      ///< высота кадра
#define REPS 20     ///< повторов каждого замера (берётся среднее)

/**
 * @brief Текущее время, мс.
 */
static double now_ms(void)
{
    return cv::getTickCount() * 1000.0 / cv::getTickFrequency();
}

/**
 * @brief Средний расход времени на features_fill() по всем ячейкам (пустой список точек).
 * @param gray кадр
 * @param dw   ширина копии для поиска (detect_w)
 * @param[out] n сколько точек нашлось
 * @return мс на один вызов
 */
static double bench_fill(const cv::Mat &gray, int dw, int &n)
{
    features_params()->detect_w = dw;
    double t0 = now_ms();
    for (int r = 0; r < REPS; r++) {
        std::vector<cv::Point2f> pts;
        features_reset();
        n = features_fill(gray, pts, NULL);
    }
    return (now_ms() - t0) / REPS;
}

/**
 * @brief Замер отдельных операций над одной ячейкой (как внутри features_fill).
 * @param gray кадр
 * @param f    во сколько раз копия меньше кадра
 */
static void bench_steps(const cv::Mat &gray, int f)
{
    int cw = W / f / GRID_COLS, ch = H / f / GRID_ROWS;     // ячейка на копии
    cv::Rect fc(4 * cw * f, 2 * ch * f, cw * f, ch * f);    // ячейка (4, 2) на полном кадре
    cv::Mat small, ev, eig, emax, sat, ch6[6];
    double t[5] = { 0 };
    std::vector<cv::Point2f> corners(4, cv::Point2f(fc.x + fc.width / 2.0f, fc.y + fc.height / 2.0f));
    for (int r = 0; r < REPS; r++) {
        double a = now_ms();
        cv::resize(gray(fc), small, cv::Size(cw, ch), 0, 0, cv::INTER_AREA);
        double b = now_ms();
        cv::cornerEigenValsAndVecs(small, ev, 3, 3);
        double c = now_ms();
        cv::split(ev, ch6);
        cv::min(ch6[0], ch6[1], eig);
        cv::max(ch6[0], ch6[1], emax);
        double d = now_ms();
        sat = small >= 230;
        cv::dilate(sat, sat, cv::Mat(), cv::Point(-1, -1), 2);
        double e = now_ms();
        std::vector<cv::Point2f> c4 = corners;
        cv::cornerSubPix(gray, c4, cv::Size(2 * f, 2 * f), cv::Size(-1, -1),
                         cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 10, 0.05));
        double g = now_ms();
        t[0] += b - a; t[1] += c - b; t[2] += d - c; t[3] += e - d; t[4] += g - e;
    }
    printf("    one cell %dx%d (÷%d): resize %.3f  eigen %.3f  split/min/max %.3f  glare mask %.3f  "
           "cornerSubPix(4 pts) %.3f ms\n", cw, ch, f, t[0] / REPS, t[1] / REPS, t[2] / REPS, t[3] / REPS, t[4] / REPS);
}

/**
 * @brief Точка входа: прочитать кадр, сделать замеры с потоками OpenCV по умолчанию и с одним.
 * @param argc число аргументов
 * @param argv argv[1] — файл с кадром UYVY 1920×1080
 * @return 0 — успех, 1 — ошибка
 */
int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s frame.uyvy\n", argv[0]); return 1; }
    FILE *fl = fopen(argv[1], "rb");
    if (!fl) { perror(argv[1]); return 1; }
    cv::Mat uyvy(H, W, CV_8UC2);
    size_t got = fread(uyvy.data, 1, W * H * 2, fl);
    fclose(fl);
    if (got != (size_t)W * H * 2) { fprintf(stderr, "short file: %zu bytes\n", got); return 1; }
    cv::Mat gray;
    cv::extractChannel(uyvy, gray, 1);      // UYVY: яркость — второй байт каждой пары

    int dws[] = { 320, 480, 640 };
    int threads_default = cv::getNumThreads();
    for (int pass = 0; pass < 2; pass++) {
        cv::setNumThreads(pass == 0 ? threads_default : 1);
        printf("OpenCV threads: %d\n", cv::getNumThreads());
        for (int i = 0; i < 3; i++) {
            int n = 0;
            double ms = bench_fill(gray, dws[i], n);
            printf("  detect_w %d: features_fill (50 cells) %.2f ms = %.3f ms/cell, %d points\n",
                   dws[i], ms, ms / (GRID_COLS * GRID_ROWS), n);
            bench_steps(gray, (int)(W / (float)dws[i] + 0.5f));
        }
    }
    return 0;
}
