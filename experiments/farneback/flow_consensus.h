/** @file flow_consensus.h
 * @brief Оценка общего движения земли по плотному полю векторов DIS или Фарнебека.
 */
#pragma once
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace dense_vo {

/** @brief Вычислить 50-й процентиль допускаемых ошибок без полной сортировки.
 * @param[in,out] values Непустой временный массив, порядок элементов изменится.
 * @return Средний по порядку элемент.
 */
inline float median(std::vector<float> &values)
{
    auto middle=values.begin()+values.size()/2;
    std::nth_element(values.begin(),middle,values.end());
    return *middle;
}

/** @brief Аппроксимировать локальное поле аффинной моделью и вернуть перенос центра кадра.
 * @param[in] previous Предыдущий серый кадр в масштабе поля.
 * @param[in] current Выровненный текущий кадр.
 * @param[in] valid Общая маска входных кадров.
 * @param[in] flow Поле CV_32FC2 из previous в current.
 * @param[in] margin Отступ, исключающий влияние края рабочей области.
 * @param[out] center Перенос в пикселях рабочей копии при успешной проверке.
 * @return true при пространственно распределённой поддержке и коррелированной текстуре.
 */
inline bool consensus(const cv::Mat &previous,const cv::Mat &current,const cv::Mat &valid,
                      const cv::Mat &flow,int margin,cv::Point2d &center)
{
    cv::Mat inside;
    cv::erode(valid,inside,cv::getStructuringElement(cv::MORPH_RECT,{2*margin+1,2*margin+1}),
              {-1,-1},1,cv::BORDER_CONSTANT,0);
    struct Sample {
        cv::Vec3d basis;   ///< Координаты относительно центра, нормированные по размеру кадра.
        cv::Vec2f motion;  ///< Модельное перемещение из плотного поля, пиксели.
        cv::Point p;      ///< Индекс пикселя опоры.
    };
    std::vector<Sample> samples;
    std::vector<float> vx,vy,errors;
    const int stride=std::max(3,previous.cols/48);
    for (int y=margin;y<previous.rows-margin;y+=stride) {
        for (int x=margin;x<previous.cols-margin;x+=stride) {
            if (!inside.at<uchar>(y,x)) continue;
            const auto v=flow.at<cv::Vec2f>(y,x);
            if (!std::isfinite(v[0]) || !std::isfinite(v[1]) ||
                std::abs(v[0])>previous.cols/3 || std::abs(v[1])>previous.rows/3) continue;
            const int xx=cvRound(x+v[0]), yy=cvRound(y+v[1]);
            if (xx<1 || yy<1 || xx+1>=previous.cols || yy+1>=previous.rows || !inside.at<uchar>(yy,xx)) continue;
            const int gx=previous.at<uchar>(y,x+1)-previous.at<uchar>(y,x-1);
            const int gy=previous.at<uchar>(y+1,x)-previous.at<uchar>(y-1,x);
            if (gx*gx+gy*gy<16) continue;
            samples.push_back({{1,(x+0.5)/previous.cols-.5,(y+0.5)/previous.rows-.5},v,{x,y}});
            vx.push_back(v[0]); vy.push_back(v[1]);
        }
    }
    if (samples.size()<20) return false;
    cv::Matx<double,3,2> fit(median(vx),median(vy),0,0,0,0);
    double cutoff=0;
    for (int iter=0;iter<3;++iter) {
        errors.clear();
        for (const auto &s:samples)
            errors.push_back(static_cast<float>(cv::norm(cv::Vec2d(s.motion)-fit.t()*s.basis)));
        cutoff=std::max(0.75,2.8*median(errors));
        cv::Matx33d gram=cv::Matx33d::zeros();
        cv::Matx<double,3,2> rhs=cv::Matx<double,3,2>::zeros();
        for (const auto &s:samples) {
            const auto err=cv::Vec2d(s.motion)-fit.t()*s.basis;
            const double w=1-err.dot(err)/(cutoff*cutoff);
            if (w<=0) continue;
            gram+=(s.basis*s.basis.t())*(w*w);
            rhs+=(s.basis*cv::Vec2d(s.motion).t())*(w*w);
        }
        if (!cv::solve(gram,rhs,fit,cv::DECOMP_CHOLESKY)) return false;
    }
    // Проверяем исходные пиксели в позициях, предсказанных одной моделью.
    // Одинаковые векторы на регулярной сетке сами по себе не доказывают совпадение изображений.
    double sum_a=0,sum_b=0,sum_aa=0,sum_bb=0,sum_ab=0;
    int used=0,tiles=0;
    const double limit=std::clamp(cutoff,1.0,3.0);
    for (const auto &s:samples) {
        const cv::Vec2d v=fit.t()*s.basis;
        if (cv::norm(cv::Vec2d(s.motion)-v)>limit) continue;
        const double x=s.p.x+v[0], y=s.p.y+v[1];
        const int ix=cvFloor(x), iy=cvFloor(y);
        if (ix<0 || iy<0 || ix+1>=current.cols || iy+1>=current.rows || !inside.at<uchar>(iy,ix)) continue;
        const double fx=x-ix,fy=y-iy;
        const uchar *lo=current.ptr<uchar>(iy)+ix,*hi=current.ptr<uchar>(iy+1)+ix;
        const double a=previous.at<uchar>(s.p);
        const double b=(1-fy)*(lo[0]+fx*(lo[1]-lo[0]))+fy*(hi[0]+fx*(hi[1]-hi[0]));
        sum_a+=a; sum_b+=b; sum_aa+=a*a; sum_bb+=b*b; sum_ab+=a*b;
        ++used;
        tiles |= 1 << ((s.p.x>=previous.cols/2)+2*(s.p.y>=previous.rows/2));
    }
    if (used<20 || 2*used<(int)samples.size() || __builtin_popcount(static_cast<unsigned>(tiles))<3) return false;
    const double va=sum_aa-sum_a*sum_a/used, vb=sum_bb-sum_b*sum_b/used;
    if (va<used*3 || vb<used*3 || sum_ab-sum_a*sum_b/used<0.45*std::sqrt(va*vb)) return false;
    center={fit(0,0),fit(0,1)};
    return true;
}
}
