/** @file prepare.cpp
 * @brief Готовит одинаковые копии 64×36 для трёх прогонов. На stdin подаётся плоскость Y Full HD.
 */
#include "laser_spot.h"
#include <cstdio>

/** @brief Сохраняет область лазерного пятна и дважды уменьшенную яркость.
 * @return Ноль после чтения целого числа кадров и записи всех копий.
 */
int main()
{
    cv::setNumThreads(1);
    cv::Mat gray(1080,1920,CV_8U), mid, small;
    size_t n;
    while ((n = fread(gray.data,1,gray.total(),stdin)) == gray.total()) {
        cv::Rect spot = m01_spot(gray);
        int rect[] = {spot.x,spot.y,spot.width,spot.height};
        // Повторяем размеры двух ступеней RGA на ПК.
        cv::resize(gray,mid,{320,180},0,0,cv::INTER_LINEAR);
        cv::resize(mid,small,{64,36},0,0,cv::INTER_LINEAR);
        if (fwrite(rect,sizeof(rect),1,stdout)!=1 || fwrite(small.data,small.total(),1,stdout)!=1) return 1;
    }
    return n || ferror(stdin) || fflush(stdout);
}
