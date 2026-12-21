/** @file five_fit.h
 * @brief Выделение переноса в надире из локальных сдвигов орто-ФК. Проверка через ctest -R five_fit.
 */
#pragma once
#include <opencv2/core.hpp>
#include <cmath>

/** @brief Измерение в пикселях горизонтальной сетки. */
struct FivePoint {
    cv::Point2d ray; ///< Координата относительно вертикали под камерой.
    cv::Point2d flow; ///< Изменение координаты за один шаг.
    double weight=1; ///< Доверие к локальному измерению до объединения.
};

/** @brief Модель малых приращений на плоскости. */
struct FiveFit {
    cv::Point2d delta; ///< Перенос в начале координат.
    double spin=0; ///< Коэффициент касательного поля, приближённо радианы.
    double scale=0; ///< Относительное расширение.
    double scatter=0; ///< СКО остатков в пикселях.
    int count=0; ///< Размер согласованной группы.
};

/** @brief Повернуть радиус на четверть оборота.
 * @param p Координаты луча. @return Касательный вектор той же длины. */
inline cv::Point2d five_turn(cv::Point2d p) { return {-p.y,p.x}; }

/** @brief Оценить общий перенос и выбранные компоненты по группе.
 * @param p До пяти окон. @param mask Биты выбранных окон. @param stage Этап 2, 3 или 4 и выше.
 * @param[out] fit Параметры при успехе. @return Достаточное покрытие без больших выбросов.
 */
inline bool five_solve(const FivePoint *p, int mask, int stage, FiveFit &fit)
{
    cv::Point2d radius,mean;
    double total=0;
    int n=0;
    for (int i=0;i<5;i++) if (mask&(1<<i)) {
        const double w=p[i].weight;
        if (!(w>0 && std::isfinite(w))) return false;
        total+=w;
        radius+=p[i].ray*w;
        mean+=p[i].flow*w;
        n++;
    }
    if (n<3) return false;
    radius*=1.0/total;
    mean*=1.0/total;
    double variance=0,radial=0,tangent=0;
    // Центрирование отделяет общий сдвиг от двух ортогональных составляющих.
    for (int i=0;i<5;i++) if (mask&(1<<i)) {
        const cv::Point2d r=p[i].ray-radius,u=p[i].flow-mean;
        variance+=p[i].weight*r.dot(r);
        radial+=p[i].weight*r.dot(u);
        tangent+=p[i].weight*five_turn(r).dot(u);
    }
    if (!(variance>total*200.*200.)) return false;
    fit.count=n;
    fit.spin=stage>=3 ? tangent/variance : 0;
    fit.scale=stage>=4 ? radial/variance : 0;
    fit.delta=mean-five_turn(radius)*fit.spin-radius*fit.scale;
    double error=0;
    for (int i=0;i<5;i++) if (mask&(1<<i)) {
        const auto diff=p[i].flow-fit.delta-five_turn(p[i].ray)*fit.spin-p[i].ray*fit.scale;
        if (!(diff.dot(diff)<=1.5*1.5)) return false;
        error+=p[i].weight*diff.dot(diff);
    }
    fit.scatter=sqrt(error/total);
    return true;
}

/** @brief Выбрать наибольшую согласованную группу. При равенстве выбрать меньший разброс.
 * @param p Окна в порядке поступления. @param count Число измерений.
 * @param stage Модель движения. @return Результат с count=0 при нехватке данных.
 */
inline FiveFit five_consensus(const FivePoint *p, int count, int stage)
{
    FiveFit best;
    if (count<3 || count>5) return best;
    for (int mask=(1<<count)-1;mask;--mask) {
        FiveFit current;
        if (five_solve(p,mask,stage,current) && (current.count>best.count ||
            (current.count==best.count && current.scatter<best.scatter))) best=current;
        if (best.count==count) break;
    }
    return best;
}
