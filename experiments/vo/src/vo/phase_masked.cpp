/**
 * @file phase_masked.cpp
 * @brief Фазовая корреляция по общей настоящей области после относительного поворота.
 * Вычисления одинаковы на ПК и Luckfox; аппаратные блоки Rockchip не требуются.
 */
#include <math.h>
#include <algorithm>
#include <vector>
#include <opencv2/imgproc.hpp>
#include "phase_masked.h"
#include "polar_yaw.h"

/** @brief Матрица ориентации камеры в порядке курс → тангаж → крен.
 * @param roll крен @param pitch тангаж @param yaw курс @return поворот 3×3. */
static cv::Matx33d phase_rotation(double roll, double pitch, double yaw)
{
    double cr=cos(roll), sr=sin(roll), cp=cos(pitch), sp=sin(pitch), cy=cos(yaw), sy=sin(yaw);
    return cv::Matx33d(cy,-sy,0,sy,cy,0,0,0,1) *
        cv::Matx33d(cp,0,sp,0,1,0,-sp,0,cp) * cv::Matx33d(1,0,0,0,cr,-sr,0,sr,cr);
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

/** @brief Найти сдвиг, отклик и PSR по уже вырезанной общей области.
 * @param previous предыдущий кадр CV_8U @param current выровненный кадр CV_8U
 * @param scale_x масштаб по x @param scale_y масштаб по y @param[out] result результат
 * @param state пороги оценки отклика и PSR
 * @param debug 1 — сохранить цветную корреляционную поверхность. */
static void phase_correlate(const cv::Mat &previous, const cv::Mat &current,
                            double scale_x, double scale_y, const MaskedPhaseState &state,
                            MaskedPhaseResult &result, int debug)
{
    // Окно Ханна само образует пик даже на совершенно однотонной паре.
    // Такая пара не содержит информации о сдвиге и не должна считаться измерением.
    cv::Scalar input_mean, sigma_a, sigma_b;
    cv::meanStdDev(previous,input_mean,sigma_a);
    cv::meanStdDev(current,input_mean,sigma_b);
    if (sigma_a[0]<1e-6 || sigma_b[0]<1e-6) return;
    cv::Mat a,b,window;
    previous.convertTo(a,CV_32F);
    current.convertTo(b,CV_32F);
    cv::createHanningWindow(window,a.size(),CV_32F);
    cv::multiply(a,window,a);
    cv::multiply(b,window,b);
    cv::Mat fa,fb,spectrum;
    cv::dft(a,fa,cv::DFT_COMPLEX_OUTPUT);
    cv::dft(b,fb,cv::DFT_COMPLEX_OUTPUT);
    cv::mulSpectrums(fa,fb,spectrum,0,true);
    cv::Mat planes[2];
    cv::split(spectrum,planes);
    cv::Mat magnitude;
    cv::magnitude(planes[0],planes[1],magnitude);
    planes[0]/=magnitude+1e-9;
    planes[1]/=magnitude+1e-9;
    cv::merge(planes,2,spectrum);
    cv::dft(spectrum,spectrum,cv::DFT_INVERSE|cv::DFT_REAL_OUTPUT|cv::DFT_SCALE);
    double peak=0;
    cv::Point where;
    cv::minMaxLoc(spectrum,NULL,&peak,NULL,&where);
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

double masked_phase_update(MaskedPhaseState &state, const cv::Mat &gray, double focal,
                           int imu_valid, double roll, double pitch, double yaw,
                           MaskedPhaseResult &result, int debug, cv::Point2d prediction, cv::Rect spot, bool polar)
{
    double begin=cv::getTickCount();
    result=MaskedPhaseResult();
    if (!std::isfinite(prediction.x) || !std::isfinite(prediction.y)) prediction=cv::Point2d();
    int height=cvRound(gray.rows*(double)state.width/gray.cols);
    cv::Mat small;
    cv::resize(gray,small,cv::Size(state.width,height),0,0,cv::INTER_AREA);
    spot &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (!spot.empty()) {
        // INTER_AREA смешивает все исходные пиксели блока. Округляем границы наружу.
        int left = spot.x * small.cols / gray.cols;
        int right = ((spot.x + spot.width) * small.cols + gray.cols - 1) / gray.cols;
        int top = spot.y * small.rows / gray.rows;
        int bottom = ((spot.y + spot.height) * small.rows + gray.rows - 1) / gray.rows;
        for (int y = top; y < bottom; ++y) {
            uchar *row = small.ptr<uchar>(y);
            int a = left > 0 ? row[left-1] : (right < small.cols ? row[right] : 0);
            int b = right < small.cols ? row[right] : a;
            for (int x = left; x < right; ++x)
                row[x] = uchar(a + (b-a)*(x-left+1)/(right-left+1));
        }
    }
    cv::Matx33d r=imu_valid ? phase_rotation(roll,pitch,yaw) : cv::Matx33d::eye();
    result.ready=state.ready && state.previous_imu==imu_valid;
    result.reference_yaw=state.yaw;
    auto measure = [&](MaskedPhaseResult &pair, double *residual) {
        // cv::Mat присваивается без копирования пикселей. Отдельный буфер нужен,
        // иначе warpPerspective изменит small и следующий опорный получит чужую ориентацию.
        cv::Mat aligned=small.clone(),mask;
        if (imu_valid || prediction.x!=0 || prediction.y!=0) {
            double cx=gray.cols/2.0, cy=gray.rows/2.0;
            cv::Matx33d K(focal,0,cx,0,focal,cy,0,0,1);
            cv::Matx33d S(state.width/(double)gray.cols,0,0,0,height/(double)gray.rows,0,0,0,1);
            cv::Matx33d rotation=imu_valid ? K*state.previous_r.inv()*r*K.inv() : cv::Matx33d::eye();
            // После компенсации вращения переносим текущий кадр назад на прогноз.
            // FFT измеряет остаток; прогноз сам по себе измерением не является.
            cv::Matx33d translation(1,0,-prediction.x,0,1,-prediction.y,0,0,1);
            cv::Matx33d W=S*translation*rotation*S.inv();
            cv::warpPerspective(small,aligned,cv::Mat(W),small.size(),cv::INTER_LINEAR,cv::BORDER_CONSTANT);
            mask.create(small.size(),CV_8U);
            mask.setTo(cv::Scalar(255));
            cv::warpPerspective(mask,mask,cv::Mat(W),small.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT);
            cv::erode(mask,mask,cv::Mat());
            pair.overlap=cv::countNonZero(mask)/(double)mask.total();
        } else {
            pair.overlap=1;
        }
        cv::Rect roi=!mask.empty() ? phase_valid_rect(mask) : cv::Rect(0,0,small.cols,small.rows);
        pair.roi=roi;
        pair.crop=roi.area()/(double)small.total();
        if (debug) {
            state.previous.copyTo(pair.previous);
            aligned.copyTo(pair.aligned);
            if (mask.empty()) mask=cv::Mat(small.size(),CV_8U,cv::Scalar(255));
            mask.copyTo(pair.mask);
        }
        if (pair.overlap>=state.min_overlap && pair.crop>=state.min_crop && roi.width>=8 && roi.height>=8) {
            phase_correlate(state.previous(roi),aligned(roi),gray.cols/(double)state.width,
                            gray.rows/(double)height,state,pair,debug);
            const cv::Point2d local(pair.delta.x*small.cols/gray.cols,pair.delta.y*small.rows/gray.rows);
            pair.delta+=prediction;
            pair.accepted=pair.response>0 && pair.response>=state.min_response && pair.psr>=state.min_psr;
            if (residual && pair.accepted) {
                double correction=0;
                if (polar_yaw_residual(state.previous(roi),aligned(roi),local,correction))
                    *residual=correction;
            }
        }
    };
    if (result.ready) {
        double residual=0;
        measure(result,polar && imu_valid ? &residual : nullptr);
        // Измеряем перенос повторно с уточнённой ориентацией; слабый повтор откатываем.
        if (std::abs(residual)>0.1*CV_PI/180) {
            const double corrected=yaw+0.25*residual;
            const cv::Matx33d prior=r;
            r=phase_rotation(roll,pitch,corrected);
            MaskedPhaseResult refined;
            refined.ready=result.ready;
            refined.reference_yaw=result.reference_yaw;
            measure(refined,nullptr);
            if (refined.accepted && refined.response>=0.95*result.response) {
                result=refined;
                yaw=corrected;
            } else r=prior;
        }
    }
    small.copyTo(state.previous);
    state.previous_r=r;
    state.yaw=yaw;
    state.previous_imu=imu_valid;
    state.ready=1;
    return (cv::getTickCount()-begin)*1000/cv::getTickFrequency();
}
