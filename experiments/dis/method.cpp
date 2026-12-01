/** @file method.cpp
 * @brief Двухкадровая одометрия на основе плотного обратного поиска участков DIS.
 */
#include "../farneback/flow_consensus.h"
#include <opencv2/video/tracking.hpp>

/** @brief Измерить перенос центра кадра по плотному полю DIS с робастной агрегацией.
 * @param[in] prev Опорный одноканальный кадр CV_8U.
 * @param[in] curr Выровненный относительно опоры текущий кадр того же размера.
 * @param[in] mask Маска общей видимой области CV_8U, ненулевые пиксели участвуют в проверке.
 * @param[in] variant 0 — ultrafast, 1 — fast, 2 — medium.
 * @param[out] delta Перемещение текстуры prev → curr в пикселях входной копии при успехе.
 * @return true при пространственно распределённом подтверждённом движении.
 */
bool dis_motion(const cv::Mat &prev,const cv::Mat &curr,const cv::Mat &mask,int variant,cv::Point2d &delta)
{
    if (variant<0 || variant>2 || prev.type()!=CV_8UC1 || curr.type()!=CV_8UC1 || mask.type()!=CV_8UC1 ||
        prev.size()!=curr.size() || prev.size()!=mask.size() || prev.cols<64 || prev.rows<40) return false;
    // В объекте хранятся переиспользуемые буферы вычислений. Каждый поток получает свой объект.
    static thread_local cv::Ptr<cv::DISOpticalFlow> engines[3];
    if (engines[variant].empty()) engines[variant]=cv::DISOpticalFlow::create(variant);
    cv::Mat field;
    engines[variant]->calc(prev,curr,field);
    return dense_vo::consensus(prev,curr,mask,field,8,delta);
}
