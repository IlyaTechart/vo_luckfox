/** @file method.cpp
 * @brief Пирамидальный поиск текстурных блоков по пространственной нормированной корреляции.
 */
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
/** @brief Найти перенос блока к текущему кадру, отсекая кандидаты с неполной маской.
 * @param[in] a Опора. @param[in] b Текущий кадр. @param[in] valid Полностью видимые центры блоков.
 * @param[in] block Квадрат образца в опоре. @param[in] guess Прогноз переноса, пиксели сетки.
 * @param[in] radius Полуширина поиска. @param[in] threshold Минимальный коэффициент ZNCC.
 * @param[in] unique Включить проверку второго пика. @param[out] step Измеренный перенос.
 * @return true при однозначном внутреннем максимуме.
 */
bool match(const cv::Mat &a,const cv::Mat &b,const cv::Mat &valid,cv::Rect block,
           cv::Point guess,int radius,double threshold,bool unique,cv::Point2d &step)
{
    const cv::Point half(block.width/2,block.height/2);
    if (!valid.at<uchar>(block.tl()+half)) return false;
    cv::Scalar mean,sd;
    cv::meanStdDev(a(block),mean,sd);
    if (sd[0]<2) return false;
    cv::Rect search(block.tl()+guess-cv::Point(radius,radius),block.size()+cv::Size(2*radius,2*radius));
    search&=cv::Rect({},b.size());
    if (search.width<block.width+2 || search.height<block.height+2) return false;
    cv::Mat response;
    cv::matchTemplate(b(search),a(block),response,cv::TM_CCOEFF_NORMED);
    cv::Rect centers(search.tl()+half,response.size());
    response.setTo(-1,valid(centers)==0);
    cv::Point p;
    double peak;
    cv::minMaxLoc(response,nullptr,&peak,nullptr,&p);
    if (peak<threshold || p.x==0 || p.y==0 || p.x==response.cols-1 || p.y==response.rows-1) return false;
    step=cv::Point2d(search.tl()+p-block.tl());
    for (int i=0;i<2;++i) {
        cv::Point axis(i==0,i==1);
        double l=response.at<float>(p-axis),r=response.at<float>(p+axis);
        double d=2*peak-l-r;
        double correction=d>1e-7 ? std::clamp(0.5*(r-l)/d,-0.5,0.5) : 0;
        if (i==0) step.x+=correction; else step.y+=correction;
    }
    if (!unique) return true;
    cv::Rect ignore(p-cv::Point(2,2),cv::Size(5,5));
    response(ignore&cv::Rect({},response.size())).setTo(-1);
    double rival;
    cv::minMaxLoc(response,nullptr,&rival);
    return peak-rival>=0.035;
}
}

/** @brief Измерить общий сдвиг через локальные максимумы ZNCC и согласие независимых блоков.
 * @param[in] prev Опора CV_8U. @param[in] curr Выровненный текущий кадр CV_8U.
 * @param[in] mask Общая видимость опоры и текущего кадра, ненулевые пиксели действительны.
 * @param[in] variant Профиль 0–2 из README. @param[out] delta Перенос текстуры prev → curr, пиксели входа.
 * @return true при согласии не менее трёх блоков и большинства измерений.
 */
bool zncc_motion(const cv::Mat &prev,const cv::Mat &curr,const cv::Mat &mask,int variant,cv::Point2d &delta)
{
    if (variant<0 || variant>2 || prev.cols<80 || prev.rows<60 || prev.size()!=curr.size()) return false;
    cv::Mat a,b,valid,full_valid;
    cv::pyrDown(prev,a); cv::pyrDown(curr,b);
    cv::pyrDown(mask,valid); cv::compare(valid,255,valid,cv::CMP_EQ);
    const int half=variant==2?8:6;
    const int fine_half=2*half;
    cv::erode(valid,valid,cv::getStructuringElement(cv::MORPH_RECT,{2*half+1,2*half+1}),{-1,-1},1,cv::BORDER_CONSTANT,0);
    cv::erode(mask,full_valid,cv::getStructuringElement(cv::MORPH_RECT,{2*fine_half+1,2*fine_half+1}),{-1,-1},1,cv::BORDER_CONSTANT,0);
    int cols=variant==0?4:5;
    int rows=3;
    std::vector<cv::Point2d> steps;
    for (int y=0;y<rows;++y) for (int x=0;x<cols;++x) {
        const cv::Point center((2*x+1)*a.cols/(2*cols),(2*y+1)*a.rows/(2*rows));
        const cv::Rect coarse(center-cv::Point(half,half),cv::Size(2*half+1,2*half+1));
        const cv::Rect fine(center*2-cv::Point(fine_half,fine_half),cv::Size(2*fine_half+1,2*fine_half+1));
        if ((coarse&cv::Rect({},a.size()))!=coarse || (fine&cv::Rect({},prev.size()))!=fine) continue;
        cv::Point2d shift,refined;
        if (!match(a,b,valid,coarse,{},variant==0?12:22,0.62,true,shift)) continue;
        cv::Point guess(cvRound(2*shift.x),cvRound(2*shift.y));
        if (match(prev,curr,full_valid,fine,guess,3,0.68,false,refined)) steps.push_back(refined);
    }
    size_t best=0;
    cv::Point2d sum{};
    for (const auto &center:steps) {
        size_t votes=0;
        cv::Point2d support{};
        for (const auto &step:steps) {
            if (cv::norm(step-center)>1.6) continue;
            support+=step;
            ++votes;
        }
        if (votes>best) { best=votes; sum=support; }
    }
    if (best<3 || best*2<steps.size()) return false;
    delta=sum*(1./best);
    return true;
}
