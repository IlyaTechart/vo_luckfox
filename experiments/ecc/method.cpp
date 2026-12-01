/** @file method.cpp
 * @brief Оценка сдвига текстуры между кадрами прямым совмещением по критерию ECC.
 */
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {

/** @brief Находит прямоугольник наибольшей площади, целиком состоящий из валидных пикселей.
 * @param[in] mask Уменьшенная маска. Значение 255 означает полное покрытие.
 * @return Прямоугольник в координатах маски.
 */
cv::Rect validRectangle(const cv::Mat &mask)
{
    cv::Rect best;
    std::vector<int> height(mask.cols+1), stack(mask.cols+1);
    for (int y=0;y<mask.rows;++y) {
        int size=0;
        for (int x=0;x<=mask.cols;++x) {
            height[x]=(x<mask.cols && mask.at<uchar>(y,x)==255) ? height[x]+1 : 0;
            while (size>0 && height[stack[size-1]]>height[x]) {
                const int h=height[stack[--size]];
                const int left=size ? stack[size-1]+1 : 0;
                if (h*(x-left)>best.area()) best={left,y+1-h,x-left,h};
            }
            stack[size++]=x;
        }
    }
    return best;
}

/** @brief Уточняет сдвиг на заданном разрешении в общей валидной области.
 * @param[in] prev Прямоугольник предыдущего кадра без заливки.
 * @param[in] curr Соответствующий прямоугольник текущего кадра.
 * @param[in] half При true изображения уменьшаются вдвое.
 * @param[in] iterations Максимум итераций ECC.
 * @param[in,out] d Сдвиг prev → curr, пиксели исходного прямоугольника.
 * @return Значение ECC, NaN при отсутствии сходимости.
 */
double refine(const cv::Mat &prev,const cv::Mat &curr,bool half,int iterations,cv::Point2d &d)
{
    cv::Mat a=prev,b=curr;
    if (half) {
        cv::resize(prev,a,{},0.5,0.5,cv::INTER_AREA);
        cv::resize(curr,b,a.size(),0,0,cv::INTER_AREA);
    }
    const double sx=double(a.cols)/prev.cols,sy=double(a.rows)/prev.rows;
    cv::Mat warp=(cv::Mat_<float>(2,3)<<1,0,float(d.x*sx),0,1,float(d.y*sy));
    try {
        const double score=cv::findTransformECC(a,b,warp,cv::MOTION_TRANSLATION,
                {cv::TermCriteria::COUNT|cv::TermCriteria::EPS,iterations,1e-5},cv::noArray(),3);
        d={warp.at<float>(0,2)/sx,warp.at<float>(1,2)/sy};
        return score;
    } catch (const cv::Exception &e) {
        if (e.code!=cv::Error::StsNoConv) throw;
        return NAN;
    }
}
}

/** @brief Оценивает перенос текстуры после внешней компенсации поворота IMU.
 * @param[in] prev Предыдущий серый кадр CV_8UC1.
 * @param[in] curr Следующий серый кадр того же размера, выровненный по ориентации.
 * @param[in] mask Общая маска CV_8UC1; 255 обозначает валидную область.
 * @param[in] variant 0 — половинное разрешение, 1 — полное, 2 — полное со встречной проверкой.
 * @param[out] delta Перенос prev → curr в пикселях переданного кадра при успехе.
 * @return true при достаточной текстуре, покрытии и успешном совмещении.
 */
bool ecc_motion(const cv::Mat &prev,const cv::Mat &curr,const cv::Mat &mask,int variant,cv::Point2d &delta)
{
    if (prev.empty() || prev.type()!=CV_8UC1 || prev.size()!=curr.size() ||
        curr.type()!=prev.type() || mask.size()!=prev.size() || mask.type()!=CV_8UC1 ||
        variant<0 || variant>2) return false;
    const int shrink=4;
    const cv::Size reduced(prev.cols/shrink,prev.rows/shrink);
    if (reduced.width<24 || reduced.height<16) return false;
    const cv::Rect grid(0,0,reduced.width*shrink,reduced.height*shrink);
    cv::Mat a,b,m;
    cv::resize(mask(grid),m,reduced,0,0,cv::INTER_AREA);
    const cv::Rect roi=validRectangle(m);
    if (roi.area()<reduced.area()/6 || roi.width<22 || roi.height<14) return false;
    const cv::Rect full(roi.x*shrink,roi.y*shrink,roi.width*shrink,roi.height*shrink);
    cv::resize(prev(full),a,roi.size(),0,0,cv::INTER_AREA);
    cv::resize(curr(full),b,roi.size(),0,0,cv::INTER_AREA);

    // Грубый старт нужен итерационному ECC при сдвиге на несколько десятков пикселей.
    const int mx=std::min(11,a.cols/4), my=std::min(10,a.rows/4);
    const cv::Rect center(mx,my,a.cols-2*mx,a.rows-2*my);
    const cv::Mat patch=a(center);
    cv::Scalar mean,sigma;
    cv::meanStdDev(patch,mean,sigma);
    if (sigma[0]<1.5) return false;
    cv::Mat dx,dy;
    cv::Sobel(patch,dx,CV_32F,1,0,3);
    cv::Sobel(patch,dy,CV_32F,0,1,3);
    const double xx=dx.dot(dx), yy=dy.dot(dy), xy=dx.dot(dy);
    if ((xx+yy-std::hypot(xx-yy,2*xy)) / (2*patch.total())<2) return false;

    cv::Mat scores;
    cv::matchTemplate(b,patch,scores,cv::TM_CCOEFF_NORMED);
    double peak;
    cv::Point loc;
    cv::minMaxLoc(scores,nullptr,&peak,nullptr,&loc);
    if (peak<0.35 || loc.x==0 || loc.y==0 || loc.x==scores.cols-1 || loc.y==scores.rows-1) return false;
    cv::Point2d estimate((loc.x-mx)*shrink,(loc.y-my)*shrink);
    const double first=refine(prev(full),curr(full),true,9,estimate);
    if (!std::isfinite(first) || first<0.55) return false;
    if (variant>0) {
        const double score=refine(prev(full),curr(full),false,7,estimate);
        if (!std::isfinite(score) || score<0.55) return false;
    }
    if (variant==2) {
        cv::Point2d reverse=-estimate;
        const double score=refine(curr(full),prev(full),false,7,reverse);
        if (!std::isfinite(score) || score<0.65 || cv::norm(estimate+reverse)>0.6) return false;
        estimate=(estimate-reverse)*0.5;
    }
    if (!std::isfinite(estimate.x) || !std::isfinite(estimate.y) ||
        std::abs(estimate.x)>mx*shrink || std::abs(estimate.y)>my*shrink) return false;
    delta=estimate;
    return true;
}
