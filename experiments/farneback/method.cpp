/** @file method.cpp
 * @brief Двухкадровая одометрия по полиномиальному разложению Фарнебека.
 */
#include "flow_consensus.h"
#include <opencv2/video/tracking.hpp>

/** @brief Измерить остаточное перемещение центра текстуры после компенсации IMU.
 * @param[in] prev Опорный серый кадр CV_8U, владельцем остаётся стенд.
 * @param[in] curr Текущий кадр той же геометрии.
 * @param[in] mask Совместно валидные пиксели в системе координат опоры, CV_8U.
 * @param[in] variant Номер предустановки от 0 до 2.
 * @param[out] delta Перемещение prev → curr в пикселях исходной сетки при успехе.
 * @return true при достаточном согласии плотного поля и исходных яркостей.
 */
bool farneback_motion(const cv::Mat &prev,const cv::Mat &curr,const cv::Mat &mask,int variant,cv::Point2d &delta)
{
    if (variant<0 || variant>2 || prev.type()!=CV_8UC1 || curr.type()!=CV_8UC1 || mask.type()!=CV_8UC1 ||
        prev.size()!=curr.size() || prev.size()!=mask.size() || prev.cols<64 || prev.rows<40) return false;
    const double scales[]={0.50,0.75,0.75};
    const cv::Size shape(cvRound(prev.cols*scales[variant]),cvRound(prev.rows*scales[variant]));
    cv::Mat a,b,m;
    cv::resize(prev,a,shape,0,0,cv::INTER_AREA);
    cv::resize(curr,b,shape,0,0,cv::INTER_AREA);
    cv::resize(mask,m,shape,0,0,cv::INTER_NEAREST);
    // На низкоконтрастном полу коэффициенты полинома близки к нулю.
    // Одинаковое для пары усиление поддерживает фотометрическую модель.
    cv::Scalar mean,dev;
    cv::meanStdDev(a,mean,dev,m);
    if (dev[0]<1.5) return false;
    const double gain=std::clamp(36.0/dev[0],1.0,5.0);
    a.convertTo(a,CV_8U,gain,128-gain*mean[0]);
    b.convertTo(b,CV_8U,gain,128-gain*mean[0]);
    cv::Mat field;
    const int window=variant==2?23:15, iters=variant==0?3:4;
    // Явно задаваемый грубый уровень позволяет начать с большого переноса на узком кадре.
    cv::Mat a0,b0,seed;
    const cv::Size coarse(std::max(24,a.cols/4),std::max(16,a.rows/4));
    cv::resize(a,a0,coarse,0,0,cv::INTER_AREA);
    cv::resize(b,b0,coarse,0,0,cv::INTER_AREA);
    cv::calcOpticalFlowFarneback(a0,b0,seed,.5,1,15,6,5,1.1,0);
    cv::resize(seed,field,a.size(),0,0,cv::INTER_LINEAR);
    cv::multiply(field, cv::Scalar(a.cols/double(a0.cols),a.rows/double(a0.rows)),field);
    cv::calcOpticalFlowFarneback(a,b,field,0.5,2,window,iters,5,1.1,cv::OPTFLOW_USE_INITIAL_FLOW);
    cv::Point2d shift;
    if (!dense_vo::consensus(a,b,m,field,window/2,shift)) return false;
    delta={shift.x*prev.cols/shape.width,shift.y*prev.rows/shape.height};
    return true;
}
