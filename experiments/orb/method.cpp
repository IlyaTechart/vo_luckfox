/** @file method.cpp
 * @brief Межкадровый перенос по дескрипторам ORB пары геометрически выровненных кадров.
 */
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
/** @brief Медиана непустой выборки, с усреднением центральной пары.
 * @param[in] values Копия измерений. @return Медиана.
 */
double median(std::vector<float> values)
{
    auto mid=values.begin()+values.size()/2;
    std::nth_element(values.begin(),mid,values.end());
    if (values.size()%2) return *mid;
    return 0.5*(*mid+*std::max_element(values.begin(),mid));
}

/** @brief Уточнить положения тех же углов в двух кадрах на мелком масштабе.
 * @param[in] image Серый кадр. @param[in,out] pts Согласованные точки в рабочем разрешении.
 */
void refine(const cv::Mat &image,std::vector<cv::Point2f> &pts)
{
    auto start=pts;
    cv::cornerSubPix(image,pts,cv::Size(3,3),cv::Size(-1,-1),
                     cv::TermCriteria(cv::TermCriteria::EPS|cv::TermCriteria::COUNT,8,0.02));
    for (size_t i=0;i<pts.size();++i)
        if (cv::norm(pts[i]-start[i])>2.5) pts[i]=start[i];
}
}

/** @brief Оценить сдвиг изображения на центре кадра через ORB и согласие пар.
 * @param[in] prev Предыдущий кадр CV_8U. @param[in] curr Текущий выровненный кадр CV_8U.
 * @param[in] mask Общая маска видимости, ненулевое значение разрешает поиск.
 * @param[in] variant Профиль 0–2 из README. @param[out] delta Перенос текстуры prev → curr, пиксели.
 * @return true при достаточном числе согласных пар.
 */
bool orb_motion(const cv::Mat &prev,const cv::Mat &curr,const cv::Mat &mask,int variant,cv::Point2d &delta)
{
    constexpr int caps[]={220,320,450};
    if (variant<0 || variant>2 || prev.empty() || prev.size()!=curr.size()) return false;
    cv::Mat inner;
    cv::erode(mask,inner,cv::getStructuringElement(cv::MORPH_RECT,{25,25}),{-1,-1},1,cv::BORDER_CONSTANT,0);
    auto detector=cv::ORB::create(caps[variant],1.25f,3,15,0,2,cv::ORB::HARRIS_SCORE,25,variant==2?5:9);
    std::vector<cv::KeyPoint> ka,kb;
    cv::Mat da,db;
    detector->detectAndCompute(prev,inner,ka,da);
    detector->detectAndCompute(curr,inner,kb,db);
    if (da.rows<5 || db.rows<5) return false;
    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> pairs;
    matcher.knnMatch(da,db,pairs,2);
    // При неоднозначных соответствиях оставляем лучший источник на одну конечную точку.
    std::vector<cv::DMatch> chosen(kb.size());
    for (const auto &p:pairs) {
        if (p.size()!=2 || p[0].distance>=0.82f*p[1].distance || p[0].distance>78) continue;
        auto &winner=chosen[p[0].trainIdx];
        if (p[0].distance<winner.distance) winner=p[0];
    }
    std::vector<cv::Point2f> a,b;
    std::vector<float> dx,dy;
    for (const auto &m:chosen) {
        if (m.queryIdx<0) continue;
        a.push_back(ka[m.queryIdx].pt);
        b.push_back(kb[m.trainIdx].pt);
        dx.push_back(b.back().x-a.back().x);
        dy.push_back(b.back().y-a.back().y);
    }
    if (a.size()<5) return false;
    cv::Point2f reference(median(dx),median(dy));
    if (variant>0) {
        refine(prev,a);
        refine(curr,b);
    }
    cv::Point2d sum{};
    int count=0;
    for (size_t i=0;i<a.size();++i) {
        cv::Point2f step=b[i]-a[i];
        if (cv::norm(step-reference)>2.5) continue;
        sum+=cv::Point2d(step);
        ++count;
    }
    if (count<5 || count*2<static_cast<int>(a.size())) return false;
    delta=sum*(1.0/count);
    return true;
}
