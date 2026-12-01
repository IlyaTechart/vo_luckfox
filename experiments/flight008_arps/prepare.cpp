/** @file prepare.cpp
 * @brief Готовит одинаковым фильтром две яркостные копии и координаты пятна из потока Y. */
#include "laser_spot.h"
#include <cstdio>
/** @brief Читает полные кадры из stdin; два выходных файла заданы аргументами.
 * @return Ноль после записи всех полных кадров. */
int main(int argc, char **argv) {
    if (argc != 3) return 1;
    FILE *outputs[] = {fopen(argv[1],"wb"), fopen(argv[2],"wb")};
    if (!outputs[0] || !outputs[1]) return 2;
    cv::setNumThreads(1);
    cv::Mat y(1080,1920,CV_8U), copy;
    for (;;) {
        size_t n = fread(y.data,1,y.total(),stdin);
        if (!n && feof(stdin)) break;
        if (n != y.total()) return 3;
        auto spot = m01_spot(y);
        int rect[] = {spot.x,spot.y,spot.width,spot.height};
        for (int i=0; i<2; ++i) {
            int width = i ? 240 : 64;
            cv::resize(y,copy,{width,width*9/16},0,0,cv::INTER_AREA);
            if (fwrite(rect,sizeof(rect),1,outputs[i])!=1 ||
                fwrite(copy.data,copy.total(),1,outputs[i])!=1) return 4;
        }
    }
    return fclose(outputs[0]) || fclose(outputs[1]);
}
