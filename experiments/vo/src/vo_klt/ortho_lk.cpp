/** @file ortho_lk.cpp
 * @brief Трекинг на ортопаре, с запуском пирамидального KLT на RVE при VO_RVE_ORTHO.
 * Обе платформы уточняют перенос по исходной дробной яркости и общему уравнению LK.
 */
#include "ortho_lk.h"
#include <algorithm>
#include <cmath>
#include <vector>
#include <opencv2/imgproc.hpp>
#ifdef VO_RVE_ORTHO
#include "../hw/rve_lk.h"
#else
#include <opencv2/video/tracking.hpp>
#endif

namespace {
constexpr int side = 128; ///< Сторона дополненного поля, кратная 64 для пирамид RVE.
constexpr int count = 24; ///< По шесть пробных точек в каждом из четырёх окон.
constexpr double min_corr = 0.45; ///< Минимальное сходство яркости в окне после совмещения.
#ifdef VO_RVE_ORTHO
RveLk *device; ///< Пара рабочих ячеек RVE. Используется только потоком трекера.
#endif
cv::Mat images[2]; ///< Уменьшенные кадры с полями для пирамидального поиска.
std::vector<cv::Point2f> points, tracked; ///< Начальные и найденные положения узлов.
std::vector<uchar> found; ///< Признак сходимости KLT в узле.

/** @brief Независимое измерение одной четверти видимой области. */
struct Patch {
    cv::Point2d shift; ///< Локальный перенос в пикселях ортокарты.
    double corr = 0; ///< Корреляция после уточнения.
};

/** @brief Оценить начальный перенос каждой области на пирамиде яркости.
 * @param a,b Карты опорной и новой экспозиций.
 * @param[out] seeds Целочисленные начальные сдвиги локальных окон.
 * @return false при ошибке вызова аппаратуры.
 */
bool initial(const cv::Mat &a, const cv::Mat &b, cv::Point seeds[4])
{
    const int x0=(side-a.cols)/2, y0=(side-a.rows)/2;
    // Поля нужны только для пирамиды. Уточнение ниже использует исключительно исходную ROI.
    for (int j=0; j<2; ++j) {
        cv::Mat &dst=images[j];
        const cv::Mat &src=j ? b : a;
        cv::Mat center=dst(cv::Rect(x0,y0,a.cols,a.rows));
#ifdef VO_RVE_ORTHO
        if (!rve_lk_slot_begin_write(device,j)) return false;
#endif
        src.convertTo(center,CV_8U);
        cv::copyMakeBorder(center,dst,y0,side-a.rows-y0,x0,side-a.cols-x0,
                           cv::BORDER_REFLECT_101 | cv::BORDER_ISOLATED);
#ifdef VO_RVE_ORTHO
        if (!rve_lk_slot_written(device,j)) return false;
#endif
    }
    points.clear();
    for (int j=0; j<4; ++j)
        for (int y=0; y<2; ++y)
            for (int x=0; x<3; ++x)
                points.emplace_back(x0+(3*(j%2)+x+0.5f)*a.cols/6-.5f,
                                    y0+(2*(j/2)+y+0.5f)*a.rows/4-.5f);
#ifdef VO_RVE_ORTHO
    // Вращение и прогноз уже сняты лучами ортокарты. Не дублируем их сдвигом окна.
    if (rve_lk_track(device,0,1,points,{},tracked,found)) return false;
#else
    cv::calcOpticalFlowPyrLK(images[0],images[1],points,tracked,found,cv::noArray(),
                             {11,11},2,{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,15,.02});
#endif
    for (int j=0; j<4; ++j) {
        float dx[6],dy[6];
        int n=0;
        for (int i=6*j; i<6*j+6; ++i) {
            if (!found[i]) continue;
            const cv::Point2f d=tracked[i]-points[i];
            if (!(std::abs(d.x)<a.cols*.4 && std::abs(d.y)<a.rows*.4)) continue;
            dx[n]=d.x;
            dy[n++]=d.y;
        }
        // На слабой текстуре сохраняем нулевое начальное приближение после прогноза.
        if (n<2) continue;
        std::sort(dx,dx+n);
        std::sort(dy,dy+n);
        seeds[j]={cvRound(.5f*(dx[(n-1)/2]+dx[n/2])),cvRound(.5f*(dy[(n-1)/2]+dy[n/2]))};
    }
    return true;
}

/** @brief Вес и производная интерполяции по пяти соседним отсчётам. */
struct Kernel {
    float v[5]; ///< Веса яркости.
    float d[5]; ///< Производные весов по координате.
};

/** @brief Построить полином Лагранжа для дробного переноса в пределах полупикселя.
 * @param p Смещение относительно центра пятёрки. @return Веса и их производные.
 */
Kernel kernel(float p)
{
    Kernel k{};
    for (int i=-2; i<=2; ++i) {
        float v=1, d=0;
        for (int j=-2; j<=2; ++j) {
            if (i==j) continue;
            const float t=1.f/(i-j);
            d=(d*(p-j)+v)*t;
            v*=t*(p-j);
        }
        k.v[i+2]=v;
        k.d[i+2]=d;
    }
    return k;
}

/** @brief Оценить яркость и градиент в дробной позиции одной и той же моделью.
 * @param p Центральный пиксель. @param stride Шаг строки в отсчётах.
 * @param x,y Веса интерполяции по двум осям. @return Яркость, производные X и Y.
 */
inline cv::Vec3f sample(const float *p, int stride, const Kernel &x, const Kernel &y)
{
    float value=0, gx=0, gy=0;
    for (int j=0; j<5; ++j) {
        const float *row=p+(j-2)*stride;
        float v=0, d=0;
        for (int i=0; i<5; ++i) {
            v+=row[i-2]*x.v[i];
            d+=row[i-2]*x.d[i];
        }
        value+=v*y.v[j];
        gx+=d*y.v[j];
        gy+=v*y.d[j];
    }
    return {value,gx,gy};
}

/** @brief Симметричный LK одной области с исключением постоянной разницы освещения.
 * @param a,b Выровненные карты CV_32F. @param j Номер четверти.
 * @param seed Подсказка пирамидального поиска. @return Локальная оценка либо пустое окно.
 */
Patch refine(const cv::Mat &a, const cv::Mat &b, int j, cv::Point seed)
{
    cv::Point2d shift(seed);
    Patch fit{};
    for (int iter=0; iter<4; ++iter) {
        const int ix=cvRound(shift.x), iy=cvRound(shift.y);
        const int left=2+std::max(0,-ix), top=2+std::max(0,-iy);
        const int w=a.cols-4-std::abs(ix), h=a.rows-4-std::abs(iy);
        if (w<6 || h<6) return {};
        const int x0=left+(j%2)*w/2, x1=left+(j%2+1)*w/2;
        const int y0=top+(j/2)*h/2, y1=top+(j/2+1)*h/2;
        const float u=.5f*float(shift.x-ix), v=.5f*float(shift.y-iy);
        const Kernel ax=kernel(-u), ay=kernel(-v), bx=kernel(u), by=kernel(v);
        // Обе ортокарты сдвигаем навстречу друг другу, чтобы не сглаживать только одну.
        const float za=a.at<float>(y0,x0), zb=b.at<float>(y0+iy,x0+ix);
        float aa=0,ab=0,bb=0,sa=0,sb=0,sx=0,sy=0,xx=0,xy=0,yy=0,xt=0,yt=0;
        for (int y=y0; y<y1; ++y) {
            const float *p=a.ptr<float>(y), *q=b.ptr<float>(y+iy);
            for (int x=x0; x<x1; ++x) {
                const auto l=sample(p+x,a.step1(),ax,ay);
                const auto r=sample(q+x+ix,b.step1(),bx,by);
                const float fa=l[0]-za, fb=r[0]-zb;
                const float gx=.5f*(l[1]+r[1]), gy=.5f*(l[2]+r[2]);
                sa+=fa; sb+=fb; aa+=fa*fa; ab+=fa*fb; bb+=fb*fb;
                sx+=gx; sy+=gy; xx+=gx*gx; xy+=gx*gy; yy+=gy*gy;
                xt+=gx*(fa-fb); yt+=gy*(fa-fb);
            }
        }
        const float n=(x1-x0)*(y1-y0);
        aa-=sa*sa/n; ab-=sa*sb/n; bb-=sb*sb/n;
        xx-=sx*sx/n; xy-=sx*sy/n; yy-=sy*sy/n;
        xt-=sx*(sa-sb)/n; yt-=sy*(sa-sb)/n;
        // Слабые градиенты или одиночная кромка не определяют перенос в двух осях.
        const double det=xx*yy-xy*xy;
        if (!(aa>.01*n && bb>.01*n && det>1e-4*(xx+yy)*(xx+yy))) return {};
        const cv::Point2d step((yy*xt-xy*yt)/det,(xx*yt-xy*xt)/det);
        if (!(step.dot(step)<2.25)) return {};
        shift+=step;
        fit={shift,ab/std::sqrt(aa*bb)};
        if (step.dot(step)<1.e-5) break;
    }
    return fit;
}
} // namespace

bool ortho_lk_open()
{
    points.reserve(count);
    tracked.reserve(count);
    found.reserve(count);
#ifdef VO_RVE_ORTHO
    if (device) return true;
    device=rve_lk_open(side,side,true);
    if (!device) return false;
    for (int j=0; j<2; ++j) images[j]=rve_lk_slot_mat(device,j);
#else
    for (auto &image : images) image.create(side,side,CV_8UC1);
#endif
    return true;
}

void ortho_lk_close()
{
    for (auto &image : images) image.release();
#ifdef VO_RVE_ORTHO
    if (device) rve_lk_close(device);
    device=nullptr;
#endif
}

bool ortho_lk(const cv::Mat &ref, const cv::Mat &cur, double sx, double sy,
              MaskedPhaseResult &result)
{
    result.delta={};
    result.response=0;
    result.min_response=min_corr;
    if (ref.size()!=cur.size() || ref.cols>side || ref.rows>side ||
        ref.cols<10 || ref.rows<10 || ref.channels()!=1 || cur.channels()!=1 ||
        images[0].empty() || images[1].empty()) return false;
    cv::Mat a,b;
    ref.convertTo(a,CV_32F);
    cur.convertTo(b,CV_32F);
    cv::Point seeds[4]{};
    if (!initial(a,b,seeds)) return false;
    Patch patches[4];
    for (int j=0; j<4; ++j) patches[j]=refine(a,b,j,seeds[j]);
    // Для чистого переноса достаточно одного образца. Перебираем все четыре гипотезы.
    // При наборе высоты левая и правая стороны расходятся из-за изменения масштаба.
    constexpr double radius=1.3; ///< Допуск в ячейках между оценками четвертей.
    double best=0;
    for (const auto &candidate : patches) {
        if (candidate.corr<min_corr) continue;
        int agree=0;
        double sum=0;
        cv::Point2d mean;
        for (const auto &p : patches) {
            const cv::Point2d d=p.shift-candidate.shift;
            if (p.corr<min_corr || d.dot(d)>radius*radius) continue;
            ++agree;
            sum+=p.corr;
            mean+=p.shift*p.corr;
        }
        if (agree>=2 && sum>best) {
            result.delta={sx*mean.x/sum,sy*mean.y/sum};
            result.response=sum/agree;
            best=sum;
        }
    }
    return best>0;
}
