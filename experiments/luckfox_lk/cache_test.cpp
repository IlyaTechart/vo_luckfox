/** @file cache_test.cpp
 * @brief Регрессия кэша KLT на RV1106. Запуск на свободной плате: ./klt_cache_test.
 */
#include "rve_lk.h"
#include "rga_prep.h"
#include "rk_mpi_sys.h"
#include <opencv2/imgproc.hpp>
#include <cstdio>

/** @brief Сверяет результаты двух экземпляров на одних точках, включая дробные и краевые.
 * @param[in] old Исходный LK. @param[in] cached LK с кэшем.
 * @param[in] ref Опорная ячейка. @param[in] points Координаты опоры.
 * @param[in] guess Общая подсказка сдвига в пикселях. @return true при совпадении.
 */
static bool compare_pair(RveLk *old, RveLk *cached, int ref,
                         const std::vector<cv::Point2f> &points, cv::Point guess)
{
    std::vector<cv::Point2f> first, second;
    std::vector<unsigned char> a, b;
    if (rve_lk_track(old, ref, 1-ref, points, guess, first, a) ||
        rve_lk_track(cached, ref, 1-ref, points, guess, second, b) || a != b)
        return false;
    unsigned good = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        if (!a[i]) continue;
        if (first[i] != second[i]) {
            fprintf(stderr, "point %u: (%.5f,%.5f) vs (%.5f,%.5f)\n",
                    (unsigned)i, first[i].x, first[i].y, second[i].x, second[i].y);
            return false;
        }
        ++good;
    }
    return good > points.size()/2;
}

/** @brief Перезаписывает оба слота через CPU и RGA, удерживает и меняет опорный кадр.
 * @param[in] w Ширина Y8. @param[in] h Высота Y8. @return true при успешной сверке.
 */
static bool test_size(int w, int h)
{
    RveLk *old = rve_lk_open(w, h, false);
    RveLk *cached = rve_lk_open(w, h);
    bool ok = old && cached;
    cv::Mat scene(h + 24, w + 24, CV_8U);
    cv::RNG rng(314159);
    rng.fill(scene, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(scene, scene, cv::Size(5,5), 1.0);
    std::vector<cv::Point2f> points{{0,0}, {(float)w-1,(float)h-1}};
    for (int y = 30; y < h-20; y += h/8)
        for (int x = 30; x < w-20; x += w/16)
            points.emplace_back(x + 0.131f, y + 0.763f);
    const int slots[] = {0,1,1,1,0,0,1,0};
    for (int i = 0; ok && i < 8; ++i) {
        int slot = slots[i];
        auto input = scene(cv::Rect(i*3, i, w, h));
        input.copyTo(rve_lk_slot_mat(old, slot));
        rve_lk_slot_written(old, slot);
        if (i % 2) {
            ok = rga_scale_gray(rve_lk_slot_read_fd(old, slot), w, h,
                                rve_lk_slot_fd(cached, slot), w, h) == 0;
        } else {
            input.copyTo(rve_lk_slot_mat(cached, slot));
            rve_lk_slot_written(cached, slot);
        }
        if (ok && i) {
            for (auto guess : {cv::Point(), cv::Point(4,-3), cv::Point(-7,2), cv::Point()}) {
                if (!compare_pair(old, cached, 1-slot, points, guess)) {
                    fprintf(stderr, "%dx%d frame %d guess (%d,%d)\n", w,h,i,guess.x,guess.y);
                    ok = false;
                    break;
                }
            }
        }
    }
    rve_lk_close(cached);
    rve_lk_close(old);
    return ok;
}

/** @brief Проверяет размеры основной и грубой ячеек. @return 0 при успехе. */
int main()
{
    if (RK_MPI_SYS_Init()) return 1;
    rve_lk_set_min_eig(40);
    bool ok = test_size(1920,1080) && test_size(320,180);
    RK_MPI_SYS_Exit();
    puts(ok ? "KLT pyramid cache: PASS" : "KLT pyramid cache: FAIL");
    return ok ? 0 : 1;
}
