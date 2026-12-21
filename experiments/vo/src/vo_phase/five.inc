/** @file five.inc
 * @brief Оценка переноса по контрольным областям. Включается только в ПК-стенд с VO_FIVE.
 */
#include "five.h"
#include "five_fit.h"
#include "../vo/capture_id.h"
#include <cstdlib>

/** @brief Спроецировать горизонтальный сдвиг в исходный кадр.
 * @param back Обратный поворот текущего кадра. @param p Исходный горизонтальный луч.
 * @param delta Сдвиг в долях высоты. @param pixel Центр окна на матрице.
 * @return Смещение окна в пикселях или NaN за горизонтом.
 */
static cv::Point2d five_predict(const cv::Matx33d &back, cv::Point2d p,
                                cv::Point2d delta, cv::Point2d pixel)
{
    const cv::Vec3d r=back*cv::Vec3d(p.x+delta.x,p.y+delta.y,1);
    if (!(r[2]>1e-5)) return {NAN,NAN};
    return cv::Point2d(klt_lens_pixel(phase_ortho_lens,{r[0]/r[2],r[1]/r[2]}))-pixel;
}

/** @brief Нормированное сходство текстуры в центре окна при дробном переносе.
 * @param left Опора 64×36. @param patch Новая область с полями.
 * @param d Смещение на матрице. @return Корреляция ясности рисунка или NaN для слабой текстуры.
 */
static double five_photo(const cv::Mat &left, const cv::Mat &patch, cv::Point2d d)
{
    const cv::Rect roi(16,8,32,20);
    cv::Mat current;
    cv::getRectSubPix(patch,roi.size(),cv::Point2f(91.5+d.x,77.5+d.y),current,CV_32F);
    double x=0,y=0,xx=0,yy=0,xy=0;
    for (int j=0;j<roi.height;j++) {
        const uchar *a=left.ptr<uchar>(roi.y+j)+roi.x;
        const float *b=current.ptr<float>(j);
        for (int i=0;i<roi.width;i++) {
            const double l=a[i],r=b[i];
            x+=l; y+=r; xx+=l*l; yy+=r*r; xy+=l*r;
        }
    }
    const double n=roi.area();
    xx-=x*x/n;
    yy-=y*y/n;
    if (std::min(xx,yy)<9*n) return NAN;
    return (xy-x*y/n)/sqrt(xx*yy);
}

void five_update(FiveHistory &history, cv::Rect spot, cv::Matx33d a, cv::Matx33d b,
                 double focal, cv::Point2d coarse, bool center, MaskedPhaseResult &result)
{
    const int stage=five_stage;
    if (!stage || (!center && stage!=8) || !(focal>0)) return;
    const auto accepted=result.delta;
    const double c=cos(result.reference_yaw),s=sin(result.reference_yaw);
    const cv::Matx33d level(c,s,0,-s,c,0,0,0,1);
    a=level*a;
    b=level*b;
    const auto back=b.t();
    int votes=0,bad=0,good=0;
    FivePoint points[5];
    points[0]={phase_horizontal_ray(a,{960,540})*focal,result.delta};
    int count=center ? 1 : 0;
    const bool measure=stage>=2;
    const bool photo=stage!=6 && center;
    for (int i=1;i<5;i++) {
        const cv::Point2d pixel=cv::Point(960,540)+five_offset[i];
        const cv::Point2d p=phase_horizontal_ray(a,pixel);
        const auto d=five_predict(back,p,coarse/focal,pixel);
        const auto fine=five_predict(back,p,result.delta/focal,pixel);
        const cv::Rect area=PHASE_PATCH+five_offset[i];
        if (!(cv::norm(d)<=60 && cv::norm(fine)<=60) ||
            !(area&history.spot).empty() || !(area&spot).empty()) continue;
        const cv::Mat patch=five_patch(i);
        if (measure) {
            const cv::Point jump(cvRound(d.x),cvRound(d.y));
            const cv::Mat &l=history.left[i],r=patch(PHASE_CENTER+jump);
            // Оцениваем остаток по исходным пикселям. Не суммируем поворот IMU дважды.
            if (phase_sharpness_ratio(l,r,{1,0})>=.7 && phase_sharpness_ratio(l,r,{0,1})>=.7) {
                MaskedPhaseResult match;
                phase_correlate(l,r,1,1,history.fine,match,0,true);
                const auto shift=cv::Point2d(jump)+match.delta;
                if (match.response>=.25 && match.psr>=8 && cv::norm(shift-d)<=4) {
                    const auto flow=(phase_horizontal_ray(b,pixel+shift)-p)*focal;
                    if (std::isfinite(flow.x) && std::isfinite(flow.y))
                        points[count++]={p*focal,flow};
                }
            }
        }
        if (!photo) continue;
        const double change=five_photo(history.left[i],patch,fine)-five_photo(history.left[i],patch,d);
        if (!std::isfinite(change)) continue;
        votes++;
        good+=change>.005;
        bad+=change<-.005;
    }
    // Отклоняем уточнение только когда большинство независимых окон уверенно против.
    const bool reject=bad>=2 && bad*2>votes;
    const FiveFit fit=five_consensus(points,count,stage);
    // При нехватке согласованных окон сохраняем решение предыдущего этапа.
    const bool use=fit.count>=((!center || stage>=9) ? 4 : 3) && cv::norm(fit.delta-coarse)<=4;
    if (reject) result.delta=coarse;
    else if (use) result.delta=fit.delta;
    double weight=reject ? 0. : 1.;
    if (stage==5 && !reject) {
        // Согласованность влияет только на уточнение. Нулевой вес возвращает первую ФК.
        const double support=use ? (fit.count/5.)/(1+fit.scatter*fit.scatter) : 0.;
        const double evidence=votes ? (good-bad)/double(votes) : 0.;
        weight=std::clamp(.5+.25*support+.25*evidence,0.,1.);
        result.delta=coarse+(result.delta-coarse)*weight;
    }
    if (stage>=7 && stage!=9 && use && !reject) {
        // Не тянем подтверждённый центр к грубой ФК при нехватке боковых точек.
        // Для режима 8 без центра нужна согласованность всех четырёх окон.
        weight=(fit.count/(center ? 5. : 4.))/(1+fit.scatter*fit.scatter);
        result.delta=accepted+(fit.delta-accepted)*weight;
    }
    fprintf(stderr,"FIVE %d %d %d %d %d %d %d %d %.8g %.8g %.6g %.5g\n",
            trace_capture_id,votes,good,bad,reject,count,fit.count,use&&!reject,
            fit.spin,fit.scale,fit.scatter,weight);
}
