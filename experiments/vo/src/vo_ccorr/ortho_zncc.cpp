/** @file ortho_zncc.cpp
 * @brief Пространственная ZNCC в vo_ccorr. Вызывать для пары после phase_ortho_pair.
 */
#include "ortho_zncc.h"
#include "../vo_phase/phase_masked.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

namespace {
constexpr int pixels = 64*36; ///< Штатная пара и её таблицы помещаются на стеке.
constexpr int unit = 16; ///< Яркость Q4 сохраняет доли уровня после фильтра и проекции.
constexpr int min_sd = unit/8; ///< Минимальное СКО текстуры, 0,125 уровня яркости.

/** @brief Скалярное произведение прямоугольников с общим шагом строки.
 * @param a Начало шаблона. @param b Окно поиска. @param stride Шаг в элементах.
 * @param w Ширина. @param h Высота. @return Точная сумма произведений яркостей Q4. */
static int64_t dot(const int16_t *a, const int16_t *b, int stride, int w, int h)
{
    int64_t total = 0;
#ifdef __ARM_NEON
    int64x2_t wide = vdupq_n_s64(0);
#endif
    for (int y=0; y<h; ++y) {
        const int16_t *urow=a+y*stride, *vrow=b+y*stride;
        int x=0;
#ifdef __ARM_NEON
        // Даже на ширине 512 в каждой полосе строки не более 128 произведений ±2048².
        int32x4_t lo = vdupq_n_s32(0), hi = vdupq_n_s32(0);
        for (; x+8<=w; x+=8) {
            const int16x8_t u=vld1q_s16(urow+x), v=vld1q_s16(vrow+x);
            lo=vmlal_s16(lo,vget_low_s16(u),vget_low_s16(v));
            hi=vmlal_s16(hi,vget_high_s16(u),vget_high_s16(v));
        }
        wide=vpadalq_s32(wide,vaddq_s32(lo,hi));
#endif
        for (; x<w; ++x) total+=int(urow[x])*vrow[x];
    }
#ifdef __ARM_NEON
    total+=vgetq_lane_s64(wide,0)+vgetq_lane_s64(wide,1);
#endif
    return total;
}

/** @brief Сумма по прямоугольнику из четырёх углов интегральной таблицы.
 * @param p Левый верхний угол. @param w Ширина. @param rows Высота в шагах таблицы.
 * @return Сумма яркостей или их квадратов. */
template<class T> static int64_t area(const T *p, int w, int rows)
{
    return int64_t(p[rows+w])-p[rows]-p[w]+p[0];
}

/** @brief Подготовить яркости двух окон и интегральные суммы текущего кадра.
 * @param ref Опора. @param cur Текущий кадр. @param[out] a,b Яркости Q4 со сдвигом нуля.
 * @param[out] sums Суммы текущей яркости. @param[out] squares Суммы её квадратов.
 * @return false для некорректной яркости.
 */
template<class T> static bool prepare(const cv::Mat &ref, const cv::Mat &cur,
                                      int16_t *a, int16_t *b, int *sums, int64_t *squares)
{
    const int pitch=ref.cols+1;
    std::fill_n(sums,pitch,0);
    std::fill_n(squares,pitch,0);
    for (int y=0; y<ref.rows; ++y) {
        const T *l=ref.ptr<T>(y), *r=cur.ptr<T>(y);
        const int start=(y+1)*pitch;
        sums[start]=0;
        squares[start]=0;
        int sum=0;
        int64_t square=0;
        for (int x=0; x<ref.cols; ++x) {
            if (!std::isfinite(l[x]+r[x])) return false;
            *a++=std::clamp(int(l[x]*unit+0.5f)-128*unit,-2048,2047);
            const int v=std::clamp(int(r[x]*unit+0.5f)-128*unit,-2048,2047);
            *b++=v;
            sum+=v;
            square+=v*v;
            const int i=start+x+1;
            sums[i]=sums[i-pitch]+sum;
            squares[i]=squares[i-pitch]+square;
        }
    }
    return true;
}

/** @brief Снизить притяжение параболического максимума к целой ячейке.
 * @param d Дробная часть максимума по градиенту и гессиану.
 * @param peak Отклики вокруг пика. @param step Шаг вдоль оси в элементах.
 * @param curvature Положительная кривизна в максимуме.
 * @return Уточнение в пределах половины шага.
 */
static double refine(double d, const float *peak, int step, double curvature)
{
    // Для формы C + A cos(k(x-d)) разности на расстояниях 2 и 1 дают 2(1+cos k).
    // При малой кривизне оставляем параболу, для узкой вершины ограничиваем усиление.
    const double ratio=(2.*peak[0]-peak[-2*step]-peak[2*step])/curvature;
    const double c=std::clamp(0.5*ratio-1.,-0.3,1.);
    d=std::clamp(d,-0.5,0.5);
    if (c>0.9999) return d;
    return std::atan(2*d*std::sqrt((1-c)/(1+c)))/std::acos(c);
}

/** @brief Искать положение одного и того же шаблона на всех смещениях.
 * @param a,b Яркости Q4. @param sums,squares Интегральные таблицы b.
 * @param size Размер общей области. @param rx,ry Поля поиска в обе стороны.
 * @param gap Минимальный отрыв от второго пика.
 * @param[out] result Остаточный сдвиг в ячейках и оценка надёжности.
 * @return true, если максимум подтверждён.
 */
static bool search(const int16_t *a, const int16_t *b, const int *sums, const int64_t *squares,
                   cv::Size size, int rx, int ry, MaskedPhaseResult &result, double gap)
{
    const int stride=size.width, pitch=stride+1;
    const int w=size.width-2*rx, h=size.height-2*ry;
    const int nx=2*rx+1, ny=2*ry+1;
    const int64_t n=w*h;
    const int16_t *pattern=a+ry*stride+rx;
    int64_t sa=0, aa=0;
    for (int y=0; y<h; ++y) {
        const int16_t *line=pattern+y*stride;
        for (int x=0; x<w; ++x) {
            sa+=line[x];
            aa+=line[x]*line[x];
        }
    }
    const int64_t minimum=n*n*min_sd*min_sd;
    const int64_t va=n*aa-sa*sa;
    if (va<minimum) return false;

    cv::AutoBuffer<float, 45*25> scores(nx*ny);
    double best=-2;
    int px=0,py=0;
    for (int y=0; y<ny; ++y) {
        for (int x=0; x<nx; ++x) {
            const int pos=y*pitch+x;
            const int64_t sb=area(sums+pos,w,h*pitch);
            const int64_t vb=n*area(squares+pos,w,h*pitch)-sb*sb;
            double score=-2;
            if (vb>=minimum) {
                const int64_t ab=dot(pattern,b+y*stride+x,stride,w,h);
                score=(n*ab-sa*sb)/std::sqrt(double(va)*double(vb));
            }
            scores[y*nx+x]=float(score);
            if (score>best) { best=score; px=x; py=y; }
        }
    }
    result.response=std::max(-1.,best);
    if (best<result.min_response || px==0 || py==0 || px==nx-1 || py==ny-1) return false;

    double sum=0, square=0, second=-2;
    int count=0;
    for (int y=0; y<ny; ++y) {
        for (int x=0; x<nx; ++x) {
            const double value=scores[y*nx+x];
            if (value < -1 || (std::abs(px-x)<=2 && std::abs(py-y)<=2)) continue;
            second=std::max(second,value);
            sum+=value;
            square+=value*value;
            ++count;
        }
    }
    if (!count || best-second<gap) return false;
    const double mean=sum/count;
    result.psr=(best-mean)/std::sqrt(std::max(1e-12,square/count-mean*mean));

    const float *p=scores.data()+py*nx+px;
    for (int y=-1; y<=1; ++y)
        for (int x=-1; x<=1; ++x)
            if (p[y*nx+x]<-1) return false;
    // Вторая производная по обеим осям нужна для диагональных полос.
    const double xx=2.*p[0]-p[-1]-p[1], yy=2.*p[0]-p[-nx]-p[nx];
    const double xy=(p[1-nx]+p[nx-1]-p[-1-nx]-p[nx+1])*0.25;
    const double det=xx*yy-xy*xy;
    if (xx<=0 || yy<=0 || det<0.02*xx*yy) return false;
    const double gx=(p[1]-p[-1])*0.5, gy=(p[nx]-p[-nx])*0.5;
    double dx=(yy*gx-xy*gy)/det, dy=(xx*gy-xy*gx)/det;
    if (std::abs(dx)>1 || std::abs(dy)>1) return false;
    if (px>=2 && px+2<nx && p[-2]>=-1 && p[2]>=-1) dx=refine(dx,p,1,xx);
    if (py>=2 && py+2<ny && p[-2*nx]>=-1 && p[2*nx]>=-1) dy=refine(dy,p,nx,yy);
    result.delta={px-rx+dx,py-ry+dy};
    return true;
}
} // namespace

bool ortho_zncc(const cv::Mat &ref, const cv::Mat &cur, double sx, double sy,
                MaskedPhaseResult &result, double gap)
{
    result.delta={};
    result.response=result.psr=0;
    result.min_response=0.45;
    if (ref.size()!=cur.size() || ref.type()!=cur.type() ||
        (ref.type()!=CV_8UC1 && ref.type()!=CV_32FC1) ||
        ref.cols<14 || ref.rows<14 || ref.cols>512 || ref.rows>512 ||
        !(sx>0 && sy>0 && std::isfinite(sx+sy))) return false;

    const int count=ref.cols*ref.rows, table=(ref.cols+1)*(ref.rows+1);
    cv::AutoBuffer<int16_t, 2*pixels> pair(2*count);
    cv::AutoBuffer<int, 65*37> sums(table);
    cv::AutoBuffer<int64_t, 65*37> squares(table);
    int16_t *a=pair.data(), *b=a+count;
    bool valid=ref.type()==CV_32FC1 ?
        prepare<float>(ref,cur,a,b,sums.data(),squares.data()) :
        prepare<uchar>(ref,cur,a,b,sums.data(),squares.data());
    if (!valid) return false;
    // В основном ходе сравниваем почти всё поле. При большом остатке расширяем поиск.
    const int rx=std::min(4,(ref.cols-8)/2), ry=std::min(4,(ref.rows-8)/2);
    if (!search(a,b,sums.data(),squares.data(),ref.size(),rx,ry,result,gap)) {
        const int mx=std::min({22,ref.cols/3,(ref.cols-8)/2});
        const int my=std::min({12,ref.rows/3,(ref.rows-8)/2});
        if ((mx==rx && my==ry) ||
            !search(a,b,sums.data(),squares.data(),ref.size(),mx,my,result,gap)) return false;
    }
    result.delta.x*=sx;
    result.delta.y*=sy;
    return true;
}
