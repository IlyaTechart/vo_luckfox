/**
 * @file phase_masked.cpp
 * @brief Фазовая корреляция по общей настоящей области после относительного поворота.
 * Вычисления одинаковы на ПК и Luckfox; аппаратные блоки Rockchip не требуются.
 */
#include <math.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
#include <algorithm>
#include <vector>
#include <opencv2/imgproc.hpp>
#include "phase_masked.h"
#include "phase_size.h"
#ifdef VO_PHASE_ORTHO
#include "ortho.h"
#endif
#ifdef VO_PHASE_TRACE
#include "phase_trace.h"
#endif
#ifdef VO_USE_CCORR
#include "ccorr.h"
#endif

void phase_resize_area(const cv::Mat &gray, cv::Mat &small, cv::Size size)
{
    if (gray.type()!=CV_8UC1 || gray.size()!=cv::Size(1920,1080) || size!=cv::Size(128,72)) {
        cv::resize(gray,small,size,0,0,cv::INTER_AREA);
        return;
    }

    // Для орто-ФК 64×36 каждая ячейка входа покрывает ровно 15×15 пикселей.
    // Читаем полосу построчно. Сумма столбца не превышает 3825.
    small.create(size,CV_8UC1);
    alignas(16) uint16_t cols[1920];
    for (int y=0; y<size.height; ++y) {
        std::fill_n(cols,1920,0);
        for (int k=0; k<15; ++k) {
            const uchar *row=gray.ptr<uchar>(15*y+k);
#ifdef __ARM_NEON
            for (int x=0; x<1920; x+=16) {
                const uint8x16_t v=vld1q_u8(row+x);
                vst1q_u16(cols+x,vaddw_u8(vld1q_u16(cols+x),vget_low_u8(v)));
                vst1q_u16(cols+x+8,vaddw_u8(vld1q_u16(cols+x+8),vget_high_u8(v)));
            }
#else
            for (int x=0; x<1920; ++x) cols[x]+=row[x];
#endif
        }
        uchar *dst=small.ptr<uchar>(y);
        for (int x=0; x<size.width; ++x) {
            unsigned sum=0;
            for (int k=0; k<15; ++k) sum+=cols[15*x+k];
            // Делитель нечётный, поэтому ровно половины между уровнями не бывает.
            dst[x]=(uchar)((sum+112)/225);
        }
    }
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

#ifndef VO_USE_CCORR
/** @brief Найти сдвиг, отклик и PSR по уже вырезанной общей области.
 * @param previous предыдущий кадр CV_8U или CV_32F @param current выровненный кадр того же типа
 * @param scale_x масштаб по x @param scale_y масштаб по y @param[out] result результат
 * @param state пороги оценки отклика и PSR
 * @param debug 1 — сохранить цветную корреляционную поверхность. */
static void phase_correlate(const cv::Mat &previous, const cv::Mat &current,
                            double scale_x, double scale_y, const MaskedPhaseState &state,
                            MaskedPhaseResult &result, int debug)
{
    // Окно Ханна само образует пик даже на совершенно однотонной паре.
    // Такая пара не содержит информации о сдвиге и не должна считаться измерением.
    cv::Scalar mean_a, mean_b, sigma_a, sigma_b;
    cv::meanStdDev(previous,mean_a,sigma_a);
    cv::meanStdDev(current,mean_b,sigma_b);
#ifdef VO_PHASE_TRACE
    phase_trace_contrast(sigma_a[0],sigma_b[0]);
#endif
    if (sigma_a[0]<1e-6 || sigma_b[0]<1e-6) return;
    cv::Mat a,b,window;
    // Убираем фон до окна Ханна, чтобы его неподвижный рисунок не тянул пик к нулю.
    previous.convertTo(a,CV_32F,1,-mean_a[0]);
    current.convertTo(b,CV_32F,1,-mean_b[0]);
    cv::createHanningWindow(window,a.size(),CV_32F);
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
    phase_trace_peaks(spectrum,where);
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
    if (scaled.size() == source_size && scaled.type() == CV_8UC1) {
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
            reference.release();
            cv::Mat a=state.previous, b=small;
            if (size==cv::Size(64,36) && small.size()==cv::Size(128,72)) {
                // При сдвиге меньше пикселя входной копии мелкие полосы после
                // прореживания могут дать ложный пик около нуля. Вдоль оси
                // с большим сдвигом оставляем детали для поиска совпадения.
                const int kx=fabs(prediction.x)*small.cols<full.width ? 7 : 1;
                const int ky=fabs(prediction.y)*small.rows<full.height ? 7 : 1;
                // Один и тот же фильтр для пары. Храним исходную опору,
                // поскольку для следующей пары прогноз может измениться.
                state.previous.convertTo(a,CV_32F);
                small.convertTo(b,CV_32F);
                if (kx>1 || ky>1) {
                    cv::GaussianBlur(a,a,{kx,ky},0);
                    cv::GaussianBlur(b,b,{kx,ky},0);
                }
            }
            phase_ortho_pair(a,b,state.previous_r,r,state.yaw,full,size,
                             focal,prediction,reference,aligned,mask);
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
        cv::Rect roi=!mask.empty() ? phase_valid_rect(mask) : cv::Rect(0,0,small.cols,small.rows);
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
            phase_correlate(reference(roi),aligned(roi),full.width/(double)state.width,
                            full.height/(double)height,state,result,debug);
            result.accepted=result.response>0 && result.response>=state.min_response && result.psr>=state.min_psr;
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
