/** @file five_test.cpp
 * @brief Проверка разложения поля движения в песочнице. Запуск ctest -R five_fit.
 */
#include "../src/vo_phase/five_fit.h"
#include <cstdio>

/** @brief Известные перенос, угловой и радиальный сдвиги при смещении центра поля зрения.
 * @param stage Номер модели. @param spin Коэффициент вращения.
 * @param scale Коэффициент расширения. @param outlier Внести грубую ошибку одного окна.
 * @return Успех восстановления остальных точек и переноса под камерой. */
static bool check(int stage,double spin,double scale,bool outlier)
{
    const cv::Point2d centers[]={{0,0},{-480,-270},{480,-270},{-480,270},{480,270}};
    const cv::Point2d translation(1.25,-3.75);
    FivePoint p[5];
    for (int i=0;i<5;i++) {
        const cv::Point2d r=centers[i]+cv::Point2d(152,496);
        p[i]={r, translation+cv::Point2d(scale*r.x-spin*r.y,scale*r.y+spin*r.x)};
    }
    if (outlier) p[0].flow+=cv::Point2d(14,-20);
    const FiveFit fit=five_consensus(p,5,stage);
    return fit.count==5-int(outlier) && cv::norm(fit.delta-translation)<1e-9 &&
           fabs(fit.spin-spin)<1e-10 && fabs(fit.scale-scale)<1e-10;
}

/** @brief Проверить веса на симметричных лучах с одной известной ошибкой в центре.
 * @return Успех при правильном среднем, устойчивости к общему множителю и отклонении NaN.
 */
static bool weighted()
{
    FivePoint p[5]={{{0,0},{1,0},.25},{{400,0},{}},{{-400,0},{}},
                    {{0,400},{}},{{0,-400},{}}};
    for (int pass=0;pass<2;pass++) {
        FiveFit fit;
        if (!five_solve(p,31,4,fit) || cv::norm(fit.delta-cv::Point2d(1./17,0))>1e-10 ||
            fabs(fit.spin)+fabs(fit.scale)>1e-10) return false;
        for (auto &v:p) v.weight*=2;
    }
    FiveFit bad;
    p[0].weight=NAN;
    if (five_solve(p,31,4,bad)) return false;
    p[0].weight=0;
    return !five_solve(p,31,4,bad);
}

/** @brief Выполнить тесты без зависимости от флага NDEBUG.
 * @return Ноль при совпадении с заданным переносом и отклонении вырожденных групп. */
int main()
{
    if (!weighted()) return 5;
    FivePoint empty[5]={};
    if (five_consensus(empty,5,4).count || five_consensus(empty,2,4).count) return 1;
    for (bool outlier : {false,true}) {
        if (!check(2,0,0,outlier)) return 2;
        if (!check(3,.003,0,outlier)) return 3;
        if (!check(4,-.003,.002,outlier) || !check(4,.004,-.003,outlier)) return 4;
    }
    std::puts("OK");
    return 0;
}
