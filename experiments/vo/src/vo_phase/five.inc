/** @file five.inc
 * @brief Оценка переноса по контрольным областям. Включается только в ПК-стенд с VO_FIVE.
 */
#include "five.h"
#include "five_fit.h"
#include "../vo/capture_id.h"
#include <cstdlib>

#include "five_check.inc"
#include "five_quality.inc"

void five_update(FiveHistory &history, cv::Rect spot, cv::Matx33d a, cv::Matx33d b,
                 double focal, cv::Point2d coarse, bool center, MaskedPhaseResult &result)
{
    // Оцениваем вес до подгонки поля. Модель и выбор по полоскам сохраняем для сравнения.
    const int mode=five_stage;
    const int stage=(mode==20 || mode==22) ? 4 : (mode>=17 ? 12 : mode);
    static const bool audit=getenv("VO_WINDOW_LOG")!=nullptr;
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
    if (mode==18 || mode>=20) points[0].weight=result.fine_weight;
    if (mode==19) {
        const cv::Point2d pixel(960,540);
        const auto p=phase_horizontal_ray(a,pixel);
        const auto shift=five_predict(back,p,accepted/focal,pixel);
        const auto d=five_predict(back,p,coarse/focal,pixel);
        double gain;
        five_local(history.left[0],five_patch(0),shift,d,gain);
        points[0].weight=five_gain_weight(gain);
    }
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
                    if (std::isfinite(flow.x) && std::isfinite(flow.y)) {
                        double gain=NAN,quality=NAN;
                        if (audit || mode==17 || mode==19)
                            quality=five_local(l,patch,shift,d,gain);
                        if (audit) {
                            const double test=five_audit(history,i,a,back,flow/focal,coarse/focal);
                            fprintf(stderr,"WINDOW %d %d %.8g %.8g %.8g %.8g %.8g %.8g\n",
                                    trace_capture_id,i,match.response,match.psr,cv::norm(shift-d),
                                    quality,gain,test);
                        }
                        double w=1;
                        if (mode==18 || mode==20) w=match.response;
                        if (mode>=21) w=match.fine_weight;
                        if (mode==19) w=five_gain_weight(gain);
                        if (!(mode==17 && gain<-.005)) points[count++]={p*focal,flow,w};
                    }
                }
            }
        }
        if (!photo) continue;
        const cv::Mat sample=history.left[i](cv::Rect(16,8,32,20));
        const cv::Point2d mid(91.5,77.5);
        const double change=five_score(sample,patch,mid+fine)-five_score(sample,patch,mid+d);
        if (!std::isfinite(change)) continue;
        votes++;
        good+=change>.005;
        bad+=change<-.005;
    }
    // Отклоняем уточнение только когда большинство независимых окон уверенно против.
    const bool reject=bad>=2 && bad*2>votes;
    FiveFit fit=five_consensus(points,count,stage);
    if (stage>=14) {
        // Прогноз JC02 задаёт только радиальную часть. ФК сохраняет измерение переноса и поворота.
        const bool valid=std::isfinite(five_expansion);
        if (stage==16) {
            if (!valid || !(fabs(fit.scale-five_expansion)<fabs(five_expansion)))
                fit=five_consensus(points,count,3);
        } else {
            const double radial=valid ? five_expansion : 0.;
            for (int j=0;j<count;j++) points[j].flow-=points[j].ray*radial;
            fit=five_consensus(points,count,3);
            fit.scale=radial;
        }
        fprintf(stderr,"RANGE %d %.8g %.8g\n",trace_capture_id,five_expansion,fit.scale);
    }
    // При нехватке согласованных окон сохраняем решение предыдущего этапа.
    const bool use=fit.count>=((!center || stage==9 || stage==10) ? 4 : 3) && cv::norm(fit.delta-coarse)<=4;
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
    if ((stage==7 || stage==8 || stage==10) && use && !reject) {
        // Не тянем подтверждённый центр к грубой ФК при нехватке боковых точек.
        // Для режима 8 без центра нужна согласованность всех четырёх окон.
        weight=(fit.count/(center ? 5. : 4.))/(1+fit.scatter*fit.scatter);
        result.delta=accepted+(fit.delta-accepted)*weight;
    }
    if ((stage>=11 && stage<=13) || stage==15) {
        FiveFit models[5];
        models[0].delta=accepted;
        int n=1;
        if (stage==11 || stage==15) {
            if (reject) models[n++].delta=coarse;
            else if (use) models[n++]=fit;
        } else if (stage==12) {
            models[n++].delta=coarse;
            for (int complexity=2;complexity<=4;complexity++) {
                const auto option=five_consensus(points,count,complexity);
                if (option.count>=3 && cv::norm(option.delta-coarse)<=4) models[n++]=option;
            }
        } else if (reject) {
            models[0].delta=coarse;
        } else {
            const FiveFit turn=five_consensus(points,count,3);
            if (turn.count>=3 && cv::norm(turn.delta-coarse)<=4) models[0]=turn;
            if (use) models[n++]=fit;
        }
        const int best=five_validate(a,back,focal,history,spot,models,n);
        result.delta=models[best].delta;
        fprintf(stderr,"CHECK %d %d %d %.7f %.7f\n",trace_capture_id,n,best,
                result.delta.x-accepted.x,result.delta.y-accepted.y);
    }
    fprintf(stderr,"FIVE %d %d %d %d %d %d %d %d %.8g %.8g %.6g %.5g\n",
            trace_capture_id,votes,good,bad,reject,count,fit.count,use&&!reject,
            fit.spin,fit.scale,fit.scatter,weight);
}
