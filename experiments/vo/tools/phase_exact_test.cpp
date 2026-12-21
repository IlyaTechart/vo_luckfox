/** @file phase_exact_test.cpp
 * @brief Проверка округления ФК на ПК и ARM. Запуск phase_exact_test без параметров.
 */
#include "phase_masked.h"
#include "laser_spot.h"
#include <algorithm>
#include <cstdio>

/** @brief Проверить шаг строки, все суммы и выборку пятна.
 * @return Ноль при совпадении с прямым расчётом. */
int main()
{
    cv::Mat storage(1080,1952,CV_8UC1),actual;
    cv::Mat input=storage(cv::Rect(1,0,1920,1080));
    // 15×15 байт дают 57 376 разных сумм. Проверяем и формулу NEON, и реальные пиксели.
    for (unsigned base=0; base<=57375; base+=128*72) {
        for (unsigned i=0; i<128*72; ++i) {
            const unsigned sum=std::min(base+i,57375u);
            if (((sum+112)*37283u>>23)!=(sum+112)/225) return 6;
            for (int k=0; k<225; ++k) {
                const int x=(i%128)*15+k%15, y=(i/128)*15+k/15;
                input.at<uchar>(y,x)=uchar(sum/225+(unsigned(k)<sum%225));
            }
        }
        phase_resize_area(input,actual,{128,72});
        for (unsigned i=0; i<128*72; ++i)
            if (actual.at<uchar>(i/128,i%128)!=(std::min(base+i,57375u)+112)/225) return 7;
    }
    // Случайные значения ловят перестановку столбцов и ошибки на границе строки.
    cv::RNG(42).fill(input,cv::RNG::UNIFORM,0,256);
    phase_resize_area(input,actual,{128,72});
    for (int y=0; y<72; ++y) {
        for (int x=0; x<128; ++x) {
            int sum=0;
            for (int j=0; j<15; ++j)
                for (int i=0; i<15; ++i) sum+=input.at<uchar>(15*y+j,15*x+i);
            if (actual.at<uchar>(y,x)!=(sum+112)/225) return 8;
        }
    }
    // Сравниваем с исходным путём, включая отражение у всех четырёх границ.
    for (int kx : {1,7}) for (int ky : {1,7}) {
        cv::Mat expected, filtered;
        actual.convertTo(expected,CV_32F);
        cv::GaussianBlur(expected,expected,{kx,ky},0);
        phase_filter_small(actual,filtered,kx,ky);
        if (cv::norm(filtered,expected,cv::NORM_INF)!=0) return 11;
    }
    input.setTo(209);
    if (!m01_spot(input).empty()) return 9;
    for (int x : {0,15,16,110,112}) {
        input.setTo(0);
        cv::Rect core(768+4*x,54+40,12,12);
        input(core).setTo(210);
        if (m01_spot(input)!=cv::Rect(core.x-16,core.y-16,44,56)) return 10;
    }
    puts("phase_exact: 57376 sums, random stride, filter, spot OK");
    return 0;
}
