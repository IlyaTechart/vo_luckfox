/**
 * @file phase_masked.cpp
 * @brief Фазовая корреляция по общей настоящей области после относительного поворота.
 * Каждый метод самостоятельно измеряет перенос на общей ортопаре.
 */
#include <math.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
#include <algorithm>
#include <cstring>
#include <vector>
#include <opencv2/imgproc.hpp>
#include "phase_masked.h"
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT)
#include "ortho_method.h"
#include "../vo_klt/ortho_lk.h"
#endif
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_ZNCC)
#include "ortho_method.h"
#include "../vo_ccorr/ortho_zncc.h"
#endif
#include "phase_size.h"
#include "../vo_phase/phase_profile.h"
#ifdef VO_PHASE_ORTHO
#include "ortho.h"
#include "../vo_phase/phase_pyramid.h"
#endif
#ifdef VO_PHASE_TRACE
#include "phase_trace.h"
#endif
#ifdef VO_USE_CCORR
#include "ccorr.h"
#endif

#ifdef __ARM_NEON
/** @brief Один проход фильтра [2,7,14,18,14,7,2] с суммой 64.
 * @param p Начало горизонтального окна. @return Восемь сумм, без округления. */
static inline uint16x8_t phase_horizontal(const uchar *p)
{
    uint16x8_t v=vmulq_n_u16(vmovl_u8(vld1_u8(p+3)),18);
    v=vmlaq_n_u16(v,vaddl_u8(vld1_u8(p+2),vld1_u8(p+4)),14);
    v=vmlaq_n_u16(v,vaddl_u8(vld1_u8(p+1),vld1_u8(p+5)),7);
    return vmlaq_n_u16(v,vaddl_u8(vld1_u8(p),vld1_u8(p+6)),2);
}

/** @brief Вертикальный проход по точным суммам четырёх столбцов.
 * @param p Семь строк горизонтального фильтра. @param x Номер столбца.
 * @return Суммы до 255×4096, точно представимые в float. */
static inline uint32x4_t phase_vertical(const uint16_t *const *p,int x)
{
    uint32x4_t v=vmull_n_u16(vld1_u16(p[3]+x),18);
    v=vmlal_n_u16(v,vadd_u16(vld1_u16(p[2]+x),vld1_u16(p[4]+x)),14);
    v=vmlal_n_u16(v,vadd_u16(vld1_u16(p[1]+x),vld1_u16(p[5]+x)),7);
    return vmlal_n_u16(v,vadd_u16(vld1_u16(p[0]+x),vld1_u16(p[6]+x)),2);
}
#endif

/** @brief Осевой фильтр копии 128×72 с границей REFLECT_101.
 * @param src Яркость 8 бит. @param dst Отдельный выход float. @param kx,ky Размеры ядра 1 или 7. */
void phase_filter_small(const cv::Mat &src,cv::Mat &dst,int kx,int ky)
{
    if (kx==1 && ky==1) {
        src.convertTo(dst,CV_32F);
        return;
    }
#ifdef __ARM_NEON
    CV_Assert(src.size()==cv::Size(128,72) && src.type()==CV_8U);
    dst.create(src.size(),CV_32F);
    // Достаточно семи строк. Сохраняем полную точность до последнего деления.
    uint16_t ring[7][128];
    int next=0;
    for (int y=0; y<72; ++y) {
        while (next<72 && next<=y+(ky==7 ? 3 : 0)) {
            const uchar *row=src.ptr<uchar>(next);
            uint16_t *t=ring[next%7];
            if (kx==7) {
                uchar line[134];
                std::memcpy(line+3,row,128);
                for (int i=0; i<3; ++i) {
                    line[i]=row[3-i];
                    line[131+i]=row[126-i];
                }
                for (int x=0; x<128; x+=8) vst1q_u16(t+x,phase_horizontal(line+x));
            } else {
                for (int x=0; x<128; x+=8) vst1q_u16(t+x,vmovl_u8(vld1_u8(row+x)));
            }
            ++next;
        }
        float *out=dst.ptr<float>(y);
        if (ky==7) {
            const uint16_t *p[7];
            for (int i=0; i<7; ++i) {
                int r=std::abs(y+i-3);
                p[i]=ring[(r>=72 ? 142-r : r)%7];
            }
            for (int x=0; x<128; x+=4) {
                const auto sum=phase_vertical(p,x);
                vst1q_f32(out+x,kx==7 ? vcvtq_n_f32_u32(sum,12) : vcvtq_n_f32_u32(sum,6));
            }
        } else {
            const uint16_t *t=ring[y%7];
            for (int x=0; x<128; x+=4)
                vst1q_f32(out+x,vcvtq_n_f32_u32(vmovl_u16(vld1_u16(t+x)),6));
        }
    }
#else
    src.convertTo(dst,CV_32F);
    cv::GaussianBlur(dst,dst,{kx,ky},0);
#endif
}

#ifdef __ARM_NEON
/** @brief Складывает восемь частичных сумм каждого блока без выхода из NEON.
 * @param a,b,c,d Четыре соседних блока. @return Четыре суммы до 57375. */
static inline uint16x4_t phase_sum_four(uint16x8_t a, uint16x8_t b, uint16x8_t c, uint16x8_t d)
{
    const uint16x4_t ab=vpadd_u16(vadd_u16(vget_low_u16(a),vget_high_u16(a)),
                                  vadd_u16(vget_low_u16(b),vget_high_u16(b)));
    const uint16x4_t cd=vpadd_u16(vadd_u16(vget_low_u16(c),vget_high_u16(c)),
                                  vadd_u16(vget_low_u16(d),vget_high_u16(d)));
    return vpadd_u16(ab,cd);
}

/** @brief Округляет среднее блока 15×15. @param sums Суммы яркости. @return Средние 0..255. */
static inline uint16x4_t phase_average(uint16x4_t sums)
{
    // На всём диапазоне 0..57487 деление на 225 равно умножению на 37283 со сдвигом 23.
    const uint32x4_t product=vmull_n_u16(vadd_u16(sums,vdup_n_u16(112)),37283);
    return vmovn_u32(vshrq_n_u32(product,23));
}

/** @brief Усреднить блоки 15×15 за один последовательный проход по строкам.
 * @param gray Полный кадр Y с произвольным шагом строки. @param[out] small Копия 128×72. */
#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("O3")))
#endif
static void phase_area_neon(const cv::Mat &gray, cv::Mat &small)
{
    // У каждой загрузки один лишний байт. В конце группы читаем его
    // слева, чтобы не выйти за границу последней строки кадра.
    const uint8x16_t right=vsetq_lane_u8(0,vdupq_n_u8(255),15);
    const uint8x16_t left=vsetq_lane_u8(0,vdupq_n_u8(255),0);
    for (int y=0; y<72; ++y) {
        uint16x8_t cols[128]={};
        for (int k=0; k<15; ++k) {
            const uchar *row=gray.ptr<uchar>(15*y+k);
            for (int x=0; x<128; x+=8) {
                const uchar *p=row+15*x;
                if (15*x+320<1920) {
                    __builtin_prefetch(p+256);
                    __builtin_prefetch(p+320);
                }
                for (int j=0; j<8; ++j) {
                    const auto v=vld1q_u8(p+15*j-(j==7));
                    cols[x+j]=vpadalq_u8(cols[x+j],vandq_u8(v,j==7 ? left : right));
                }
            }
        }
        uchar *dst=small.ptr<uchar>(y);
        for (int x=0; x<128; x+=8) {
            const uint16x8_t *t=cols+x;
            const auto lo=phase_sum_four(t[0],t[1],t[2],t[3]);
            const auto hi=phase_sum_four(t[4],t[5],t[6],t[7]);
            vst1_u8(dst+x,vmovn_u16(vcombine_u16(phase_average(lo),phase_average(hi))));
        }
    }
}
#endif

void phase_resize_area(const cv::Mat &gray, cv::Mat &small, cv::Size size)
{
    if (gray.type()!=CV_8UC1 || gray.size()!=cv::Size(1920,1080) || size!=cv::Size(128,72)) {
        cv::resize(gray,small,size,0,0,cv::INTER_AREA);
        return;
    }

    // Для орто-ФК 64×36 каждая ячейка входа покрывает ровно 15×15 пикселей.
    small.create(size,CV_8UC1);
#ifdef __ARM_NEON
    phase_area_neon(gray,small);
#else
    uint16_t cols[1920];
    for (int y=0; y<size.height; ++y) {
        std::fill_n(cols,1920,0);
        for (int k=0; k<15; ++k) {
            const uchar *row=gray.ptr<uchar>(15*y+k);
            for (int x=0; x<1920; ++x) cols[x]+=row[x];
        }
        uchar *dst=small.ptr<uchar>(y);
        for (int x=0; x<size.width; ++x) {
            unsigned sum=0;
            for (int k=0; k<15; ++k) sum+=cols[15*x+k];
            // Делитель нечётный, поэтому ровно половины между уровнями не бывает.
            dst[x]=(uchar)((sum+112)/225);
        }
    }
#endif
}

/** @brief Матрица ориентации камеры в порядке курс → тангаж → крен.
 * @param roll крен @param pitch тангаж @param yaw курс @param[in] axes Система наклонов. @return поворот 3×3. */
static cv::Matx33d phase_rotation(double roll, double pitch, double yaw, ImuAxes axes)
{
    const double cy=cos(yaw), sy=sin(yaw);
    return cv::Matx33d(cy,-sy,0, sy,cy,0, 0,0,1) * camera_tilt(roll,pitch,axes);
}

/** @brief Найти наибольший прямоугольник полностью настоящих пикселей.
 * @param mask маска CV_8U @return прямоугольник, пустой при отсутствии настоящих пикселей. */
static cv::Rect phase_valid_rect(const cv::Mat &mask)
{
    int w=mask.cols, h=mask.rows, best_area=0;
    cv::Rect best;
    std::vector<int> heights(w,0), stack(w+1), left(w+1);
    for (int r=0;r<h;r++) {
        for (int c=0;c<w;c++) heights[c]=mask.at<uchar>(r,c) ? heights[c]+1 : 0;
        int top=0;
        for (int c=0;c<=w;c++) {
            int height=c<w ? heights[c] : 0, begin=c;
            while (top>0 && heights[stack[top-1]]>=height) {
                int col=stack[--top], area=heights[col]*(c-left[top]);
                if (area>best_area) {
                    best_area=area;
                    best=cv::Rect(left[top],r-heights[col]+1,c-left[top],heights[col]);
                }
                begin=left[top];
            }
            stack[top]=c;
            left[top]=begin;
            top++;
        }
    }
    return best;
}

#if !defined(VO_USE_CCORR) && !defined(VO_ORTHO_KLT) && !defined(VO_ORTHO_ZNCC)
/** @brief Найти сдвиг, отклик и PSR по уже вырезанной общей области.
 * @param previous предыдущий кадр CV_8U или CV_32F @param current выровненный кадр того же типа
 * @param scale_x масштаб по x @param scale_y масштаб по y @param[out] result результат
 * @param state пороги оценки отклика и PSR
 * @param debug 1 — сохранить цветную корреляционную поверхность.
 * @param fine Для второго этапа требовать контраст от 3 и не менять диагностику основной пары. */
static void phase_correlate(const cv::Mat &previous, const cv::Mat &current,
                            double scale_x, double scale_y, MaskedPhaseState &state,
                            MaskedPhaseResult &result, int debug, bool fine=false)
{
    // Окно Ханна само образует пик даже на совершенно однотонной паре.
    // Такая пара не содержит информации о сдвиге и не должна считаться измерением.
    cv::Scalar mean_a, mean_b, sigma_a, sigma_b;
    cv::meanStdDev(previous,mean_a,sigma_a);
    cv::meanStdDev(current,mean_b,sigma_b);
#ifdef VO_PHASE_TRACE
    if (!fine) phase_trace_contrast(sigma_a[0],sigma_b[0]);
#endif
    if (std::min(sigma_a[0],sigma_b[0]) < (fine ? 3.0 : 1e-6)) return;
    cv::Mat a,b,window;
    // Убираем фон до окна Ханна, чтобы его неподвижный рисунок не тянул пик к нулю.
    previous.convertTo(a,CV_32F,1,-mean_a[0]);
    current.convertTo(b,CV_32F,1,-mean_b[0]);
    // На обычной сетке окно меняется только при изменении видимой области.
    // Не удерживаем большие матрицы у старых опор при работе на Full HD.
    if (a.cols<=64 && a.rows<=36) {
        if (state.hann.size()!=a.size()) cv::createHanningWindow(state.hann,a.size(),CV_32F);
        window=state.hann;
    } else cv::createHanningWindow(window,a.size(),CV_32F);
    cv::multiply(a,window,a);
    cv::multiply(b,window,b);
    cv::Mat fa,fb,spectrum;
    cv::dft(a,fa,cv::DFT_COMPLEX_OUTPUT);
    cv::dft(b,fb,cv::DFT_COMPLEX_OUTPUT);
    cv::mulSpectrums(fa,fb,spectrum,0,true);
    // На Full HD эти пять временных матриц занимают около 55 МиБ.
    a.release();
    b.release();
    window.release();
    fa.release();
    fb.release();
    cv::Mat planes[2];
    cv::split(spectrum,planes);
    cv::Mat magnitude;
    cv::magnitude(planes[0],planes[1],magnitude);
    planes[0]/=magnitude+1e-9;
    planes[1]/=magnitude+1e-9;
    cv::merge(planes,2,spectrum);
    // Оставляем центральные 2/3 диапазона каждой оси в нецентрированном спектре.
    int kx = spectrum.cols/3, ky = spectrum.rows/3;
    float gain = float(spectrum.total()) / ((2*kx+1)*(2*ky+1));
    for (int y=0; y<spectrum.rows; ++y) {
        auto row = spectrum.ptr<cv::Vec2f>(y);
        for (int x=0; x<spectrum.cols; ++x) {
            bool pass = std::min(x,spectrum.cols-x)<=kx && std::min(y,spectrum.rows-y)<=ky;
            row[x] *= pass ? gain : 0.f;
        }
    }
    cv::dft(spectrum,spectrum,cv::DFT_INVERSE|cv::DFT_REAL_OUTPUT|cv::DFT_SCALE);
    double peak=0;
    cv::Point where;
    cv::minMaxLoc(spectrum,NULL,&peak,NULL,&where);
#ifdef VO_PHASE_TRACE
    if (!fine) phase_trace_peaks(spectrum,where);
#endif
    result.response=peak;
    cv::Point2d integer(where.x>spectrum.cols/2 ? where.x-spectrum.cols : where.x,
                        where.y>spectrum.rows/2 ? where.y-spectrum.rows : where.y);
    cv::Point2d subpixel=integer;
    auto value = [&](int x, int y) {
        x=(x%spectrum.cols+spectrum.cols)%spectrum.cols;
        y=(y%spectrum.rows+spectrum.rows)%spectrum.rows;
        return spectrum.at<float>(y,x);
    };
    for (int axis=0;axis<2;axis++) {
        double left=axis ? value(where.x,where.y-1) : value(where.x-1,where.y);
        double right=axis ? value(where.x,where.y+1) : value(where.x+1,where.y);
        double denominator=2*(left-2*peak+right);
        double offset=fabs(denominator)>1e-12 ? (left-right)/denominator : 0;
        offset=std::max(-0.5,std::min(0.5,offset));
        if (axis) subpixel.y+=offset; else subpixel.x+=offset;
    }
    result.delta=cv::Point2d(-subpixel.x*scale_x,-subpixel.y*scale_y);
    cv::Mat background(spectrum.size(),CV_8U,cv::Scalar(255));
    cv::circle(background,where,5,cv::Scalar(0),-1);
    cv::Scalar mean,dev;
    cv::meanStdDev(spectrum,mean,dev,background);
    result.min_response = state.min_psr > 0
        ? std::max(state.min_response, mean[0] + state.min_psr * dev[0]) : state.min_response;
    result.psr=dev[0]>1e-12 ? (peak-mean[0])/dev[0] : 0;
    if (debug) {
        cv::Mat shifted(spectrum.size(),spectrum.type(),cv::Scalar(0)),gray_peak;
        int cx=spectrum.cols/2, cy=spectrum.rows/2;
        spectrum(cv::Rect(0,0,cx,cy)).copyTo(shifted(cv::Rect(spectrum.cols-cx,spectrum.rows-cy,cx,cy)));
        spectrum(cv::Rect(cx,0,spectrum.cols-cx,cy)).copyTo(shifted(cv::Rect(0,spectrum.rows-cy,spectrum.cols-cx,cy)));
        spectrum(cv::Rect(0,cy,cx,spectrum.rows-cy)).copyTo(shifted(cv::Rect(spectrum.cols-cx,0,cx,spectrum.rows-cy)));
        spectrum(cv::Rect(cx,cy,spectrum.cols-cx,spectrum.rows-cy)).copyTo(shifted(cv::Rect(0,0,spectrum.cols-cx,spectrum.rows-cy)));
        cv::normalize(shifted,gray_peak,0,255,cv::NORM_MINMAX,CV_8U);
        cv::applyColorMap(gray_peak,result.peak,cv::COLORMAP_JET);
        cv::Point center((where.x+spectrum.cols-cx)%spectrum.cols,(where.y+spectrum.rows-cy)%spectrum.rows);
        cv::circle(result.peak,center,5,cv::Scalar(80,255,80),1);
    }
}

#ifdef VO_PHASE_ORTHO
/** @brief Перенести точку матрицы на горизонтальную плоскость в системе опоры.
 * @param rot Матрица из камеры в горизонтальные оси. @param p Точка исходника.
 * @return Луч в долях высоты. */
static cv::Point2d phase_horizontal_ray(cv::Matx33d rot, cv::Point2d p)
{
    const cv::Point2d u=klt_lens_ray(phase_ortho_lens,p);
    const cv::Vec3d q=rot*cv::Vec3d(u.x,u.y,1);
    if (!(q[2]>1e-5)) return {NAN,NAN};
    return {q[0]/q[2],q[1]/q[2]};
}

/** @brief Сопоставить резкость по одной оси на соседних кадрах.
 * @param a Первое окно. @param b Второе окно. @param h Смещение на один пиксель.
 * @return Отношение меньшего градиента к большему, ноль для пустых окон. */
static double phase_sharpness_ratio(const cv::Mat &a,const cv::Mat &b,cv::Point h)
{
    const cv::Rect r(0,0,a.cols-h.x,a.rows-h.y);
    const double x=cv::norm(a(r),a(r+h),cv::NORM_L2);
    const double y=cv::norm(b(r),b(r+h),cv::NORM_L2);
    return std::min(x,y)/std::max(1e-6,std::max(x,y));
}

#ifdef VO_FIVE
#include "five.inc"
#endif

bool phase_refine(PhasePyramid &state, const cv::Mat &patch, cv::Rect spot,
                  cv::Matx33d a, cv::Matx33d b, double focal, MaskedPhaseResult &result)
{
    if (state.previous.size()!=PHASE_CENTER.size() || state.previous.type()!=CV_8UC1 ||
        patch.size()!=PHASE_PATCH.size() || patch.type()!=CV_8UC1 || !(focal>0)) return false;

    // Прогноз задан на горизонтальной плоскости в осях курса опорного кадра.
    const double c=cos(result.reference_yaw), s=sin(result.reference_yaw);
    const cv::Matx33d level(c,s,0,-s,c,0,0,0,1);
    a=level*a;
    b=level*b;
    const cv::Point2d center(960,540);
    const cv::Point2d start=phase_horizontal_ray(a,center);
    const cv::Point2d predicted=start+result.delta/focal;
    const cv::Vec3d ray=b.t()*cv::Vec3d(predicted.x,predicted.y,1);
    if (!(ray[2]>1e-5)) return false;
    const cv::Point2d guess=cv::Point2d(klt_lens_pixel(phase_ortho_lens,{ray[0]/ray[2],ray[1]/ray[2]}))-center;
    if (!(cv::norm(guess)<=PHASE_RADIUS)) return false;
    const cv::Point jump(cvRound(guess.x),cvRound(guess.y));
    const cv::Rect right=PHASE_CENTER+jump;
    if (!((PHASE_CENTER+PHASE_PATCH.tl())&state.spot).empty() ||
        !((right+PHASE_PATCH.tl())&spot).empty()) return false;

    // Резкое изменение смаза между экспозициями может дать ложный узкий пик.
    const cv::Mat &l=state.previous;
    const cv::Mat r=patch(right);
    if (phase_sharpness_ratio(l,r,{1,0})<.70 || phase_sharpness_ratio(l,r,{0,1})<.70) return false;
    MaskedPhaseResult match;
    phase_correlate(l,r,1,1,state.fine,match,0,true);
    if (!(match.response>=.25 && match.psr>=8 &&
          (result.response<.80 || match.response>=.90))) return false;

    // Целый перенос окна уже сделан. Второй пик определяет только остаток.
    const cv::Point2d measured=cv::Point2d(jump)+match.delta;
    if (!(cv::norm(measured-guess)<=4)) return false;
    const cv::Point2d delta=(phase_horizontal_ray(b,center+measured)-start)*focal;
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y)) return false;
    result.delta=delta;
    return true;
}
#endif

#endif

bool phase_compare_full_frame(const cv::Mat &previous, const cv::Mat &current,
                              cv::Point2d &shift, double &response)
{
    CV_Assert(previous.type() == CV_8UC1 && current.type() == CV_8UC1 &&
              previous.size() == current.size() && previous.cols >= 2 && previous.rows >= 2);
    // На однородном кадре само окно Ханна может создать ложный пик.
    cv::Scalar sigma_previous, sigma_current;
    cv::meanStdDev(previous, cv::noArray(), sigma_previous);
    cv::meanStdDev(current, cv::noArray(), sigma_current);
    if (sigma_previous[0] < 1e-6 || sigma_current[0] < 1e-6) {
        shift = cv::Point2d();
        response = 0;
        return false;
    }

    cv::Mat a, b, window;
    previous.convertTo(a, CV_32F);
    current.convertTo(b, CV_32F);
    cv::createHanningWindow(window, a.size(), CV_32F);
    shift = cv::phaseCorrelate(a, b, window, &response);
    return response > 0;
}

void masked_phase_init(MaskedPhaseState &state, int width, double response,
                       double overlap, double crop, double psr)
{
    state=MaskedPhaseState();
    state.width=width;
    state.min_response=response;
    state.min_overlap=overlap;
    state.min_crop=crop;
    state.min_psr=psr;
}

#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT) || defined(VO_ORTHO_ZNCC)
/** @brief Измерить обе координаты сдвига одним пространственным методом.
 * @param a,b Общая область после компенсации наклона, поворота и прогноза.
 * @param sx,sy Размер ячейки в пикселях исходного кадра.
 * @param gap Минимальный отрыв максимума ZNCC.
 * @param[out] result Остаточный перенос и оценка надёжности.
 */
static void spatial_measure(const cv::Mat &a, const cv::Mat &b, double sx, double sy,
                            double gap, MaskedPhaseResult &result)
{
    const bool lk=ortho_method()==VO_KLT;
    // Оба измерителя работают по деталям, границу берём только из видимой области.
    static cv::Mat pair[2], tmp;
    int j=0;
    for (const cv::Mat &src : {a,b}) {
        cv::GaussianBlur(src,tmp,{5,5},0,0,cv::BORDER_REFLECT_101|cv::BORDER_ISOLATED);
        cv::addWeighted(src,4,tmp,-4,128,pair[j],CV_32F);
        if (!lk) {
            // Ограничиваем вклад самых контрастных полос в единый шаблон ZNCC.
            // Добавка к дисперсии не даёт усиливать шум на однотонной земле.
            cv::Mat v=pair[j]-128, sd;
            cv::blur(v.mul(v),sd,{7,7});
            cv::sqrt(sd+12,sd);
            cv::divide(v,sd,v,20);
            pair[j]=v+128;
        }
        ++j;
    }
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT)
    if (lk) result.accepted=ortho_lk(pair[0],pair[1],sx,sy,result);
#endif
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_ZNCC)
    if (!lk) result.accepted=ortho_zncc(pair[0],pair[1],sx,sy,result,gap);
#else
    (void)gap;
#endif
#ifdef VO_MULTI_REPLAY
    ++ortho_stats().pairs;
    ortho_stats().valid+=result.accepted;
#endif
}
#endif

cv::Size phase_source_size(cv::Size full, int width)
{
    const cv::Size size = phase_copy_size(full, width);
#ifdef VO_PHASE_ORTHO
    if (phase_ortho_lens.fx > 0)
        return {std::min(full.width, 2*size.width), std::min(full.height, 2*size.height)};
#endif
    return size;
}

double masked_phase_update(MaskedPhaseState &state, const cv::Mat &gray, double focal,
                           int imu_valid, double roll, double pitch, double yaw,
                           MaskedPhaseResult &result, int debug, cv::Point2d prediction, cv::Rect spot)
{
    return masked_phase_update(state, gray, focal, imu_valid, roll, pitch, yaw, result,
                               debug, prediction, spot, cv::Mat());
}

double masked_phase_update(MaskedPhaseState &state, const cv::Mat &gray, double focal,
                           int imu_valid, double roll, double pitch, double yaw,
                           MaskedPhaseResult &result, int debug, cv::Point2d prediction, cv::Rect spot,
                           const cv::Mat &scaled, cv::Size full)
{
    double begin=cv::getTickCount();
    PhaseProfile &prof=phase_profile();
    if (phase_profile_enabled()) ++prof.attempts;
    result=MaskedPhaseResult();
    if (!std::isfinite(prediction.x) || !std::isfinite(prediction.y)) prediction=cv::Point2d();
    if (full.empty()) full = gray.size();
    const cv::Size size = phase_copy_size(full, state.width);
    const int height = size.height;
    const cv::Size source_size=phase_source_size(full,state.width);
#ifdef VO_PHASE_ORTHO
    const bool ortho=phase_ortho_lens.fx>0;
#endif
    cv::Mat small;
    spot &= cv::Rect(0, 0, full.width, full.height);
    bool prepared = scaled.size() == source_size;
#if defined(VO_MULTI_REPLAY) && defined(VO_PHASE_ORTHO)
    // В повторе Y128 нет полной яркости. Проецируем копию напрямую, без растяжения до 256×144.
    if (gray.empty() && ortho && size == cv::Size(128,72) && scaled.size() == size)
        prepared = true;
#endif
    if (prepared && scaled.type() == CV_8UC1) {
        small = spot.empty() ? scaled : scaled.clone();
    } else {
        CV_Assert(gray.size() == full);
        phase_resize_area(gray,small,source_size);
    }
    if (!spot.empty()) {
        // INTER_AREA смешивает все исходные пиксели блока. Округляем границы наружу.
        int left = spot.x * small.cols / full.width;
        int right = ((spot.x + spot.width) * small.cols + full.width - 1) / full.width;
        int top = spot.y * small.rows / full.height;
        int bottom = ((spot.y + spot.height) * small.rows + full.height - 1) / full.height;
        for (int y = top; y < bottom; ++y) {
            uchar *row = small.ptr<uchar>(y);
            int a = left > 0 ? row[left-1] : (right < small.cols ? row[right] : 0);
            int b = right < small.cols ? row[right] : a;
            for (int x = left; x < right; ++x)
                row[x] = uchar(a + (b-a)*(x-left+1)/(right-left+1));
        }
    }
    cv::Mat valid;
#ifdef VO_PHASE_ORTHO
    if (!ortho && phase_rectify_lens.fx > 0) {
        const cv::Point2d spacing(full.width/(size.width*focal),full.height/(size.height*focal));
        if (state.rectify_map.size()!=size || state.rectify_spacing!=spacing) {
            phase_rectify_map(size,spacing,state.rectify_map,state.rectify_valid);
            state.rectify_spacing=spacing;
        }
        cv::Mat corrected;
        cv::remap(small,corrected,state.rectify_map,cv::Mat(),cv::INTER_LINEAR);
        small=corrected;
        valid=state.rectify_valid;
    }
#endif
    cv::Matx33d r=imu_valid ? phase_rotation(roll,pitch,yaw,state.imu_axes) : cv::Matx33d::eye();
    result.ready=state.ready && state.previous_imu==imu_valid;
#ifdef VO_PHASE_ORTHO
    if (ortho && !imu_valid) result.ready=0;
#endif
    result.reference_yaw=state.yaw;
#ifdef VO_PHASE_TRACE
    if (result.ready && imu_valid)
        result.trace_angles = cv::Vec3d(roll-state.trace_roll,pitch-state.trace_pitch,yaw-state.yaw)*(180/CV_PI);
    state.trace_roll=roll;
    state.trace_pitch=pitch;
#endif
    if (result.ready) {
        // cv::Mat присваивается без копирования пикселей. Отдельный буфер нужен,
        // иначе warpPerspective изменит small и следующий опорный получит чужую ориентацию.
        cv::Mat reference=state.previous,aligned,mask;
#ifdef VO_PHASE_ORTHO
        if (ortho) {
            double stamp=phase_clock();
            reference.release();
            cv::Mat a=state.previous, b=small;
            if (size==cv::Size(64,36) && small.size()==cv::Size(128,72)) {
                // При сдвиге меньше пикселя входной копии мелкие полосы после
                // прореживания могут дать ложный пик около нуля. Вдоль оси
                // с большим сдвигом оставляем детали для поиска совпадения.
                // Пространственные методы на бороздах требуют сглаживания по обеим осям.
                bool symmetric=false;
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT) || defined(VO_ORTHO_ZNCC)
                symmetric=ortho_method()!=VO_PHASE;
#endif
                const int kx=symmetric || fabs(prediction.x)*small.cols<full.width ? 7 : 1;
                const int ky=symmetric || fabs(prediction.y)*small.rows<full.height ? 7 : 1;
                // Один и тот же фильтр для пары. Храним исходную опору,
                // поскольку для следующей пары прогноз может измениться.
                phase_filter_small(state.previous,a,kx,ky);
                phase_filter_small(small,b,kx,ky);
            }
            prof.blur+=phase_clock()-stamp;
            stamp=phase_clock();
            phase_ortho_pair(a,b,state.previous_r,r,state.yaw,full,size,
                             focal,prediction,reference,aligned,mask);
            prof.ortho+=phase_clock()-stamp;
            result.overlap=cv::countNonZero(mask)/double(size.area());
        } else
#endif
        if (imu_valid || prediction.x!=0 || prediction.y!=0) {
            double cx=full.width/2.0, cy=full.height/2.0;
            cv::Matx33d K(focal,0,cx,0,focal,cy,0,0,1);
            cv::Matx33d S(state.width/(double)full.width,0,0,0,height/(double)full.height,0,0,0,1);
            cv::Matx33d rotation=imu_valid ? K*state.previous_r.inv()*r*K.inv() : cv::Matx33d::eye();
            // После компенсации вращения переносим текущий кадр назад на прогноз.
            // FFT измеряет остаток; прогноз сам по себе измерением не является.
            cv::Matx33d translation(1,0,-prediction.x,0,1,-prediction.y,0,0,1);
            cv::Matx33d W=S*translation*rotation*S.inv();
            cv::warpPerspective(small,aligned,cv::Mat(W),small.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
            if (valid.empty()) {
                mask=cv::Mat(small.size(),CV_8U,cv::Scalar(255));
                cv::warpPerspective(mask,mask,cv::Mat(W),small.size(),cv::INTER_NEAREST);
            } else {
                // Обе экспозиции должны давать настоящую яркость во всей области FFT.
                cv::warpPerspective(valid,mask,cv::Mat(W),small.size(),cv::INTER_LINEAR);
                cv::compare(mask,255,mask,cv::CMP_EQ);
                cv::bitwise_and(mask,valid,mask);
            }
            cv::erode(mask,mask,cv::Mat());
            result.overlap=cv::countNonZero(mask)/(double)mask.total();
        } else {
            aligned=small;
            mask=valid;
            result.overlap=mask.empty()?1:cv::countNonZero(mask)/double(mask.total());
        }
        double stamp=phase_clock();
        // При полном перекрытии у ортопары размером 64×36 маска меньше входной копии.
        cv::Rect roi=mask.empty() ? cv::Rect(0,0,small.cols,small.rows) :
                     result.overlap==1 ? cv::Rect(0,0,mask.cols,mask.rows) : phase_valid_rect(mask);
        prof.rect+=phase_clock()-stamp;
        result.roi=roi;
        result.crop=roi.area()/(double)size.area();
        if (debug) {
            reference.convertTo(result.previous,CV_8U);
            aligned.convertTo(result.aligned,CV_8U);
            if (mask.empty()) mask=cv::Mat(small.size(),CV_8U,cv::Scalar(255));
            mask.copyTo(result.mask);
        }
        if (result.overlap>=state.min_overlap && result.crop>=state.min_crop && roi.width>=8 && roi.height>=8) {
#ifdef VO_USE_CCORR
            result.accepted=ccorr_compare(state.previous(roi),aligned(roi),full.width/(double)state.width,
                                          full.height/(double)height,result,debug,state.ccorr_min_peak_gap);
            if (result.accepted) result.delta+=prediction;
#else
            stamp=phase_clock();
            const double sx=full.width/(double)state.width, sy=full.height/(double)height;
#if defined(VO_MULTI_REPLAY) || defined(VO_ORTHO_KLT) || defined(VO_ORTHO_ZNCC)
            if (ortho_method()!=VO_PHASE)
                spatial_measure(reference(roi),aligned(roi),sx,sy,state.ccorr_min_peak_gap,result);
#endif
#if !defined(VO_ORTHO_KLT) && !defined(VO_ORTHO_ZNCC)
#ifdef VO_MULTI_REPLAY
            else
#endif
            {
#ifdef VO_MULTI_REPLAY
                ++ortho_stats().phase_pairs;
#endif
                phase_correlate(reference(roi),aligned(roi),sx,sy,state,result,debug);
                result.accepted=result.response>0 && result.response>=state.min_response && result.psr>=state.min_psr;
            }
#endif
            prof.fft+=phase_clock()-stamp;
            result.delta+=prediction;
#endif
        }
    }
    small.copyTo(state.previous);
    state.previous_r=r;
    state.yaw=yaw;
    state.previous_imu=imu_valid;
    state.ready=1;
    return (cv::getTickCount()-begin)*1000/cv::getTickFrequency();
}
