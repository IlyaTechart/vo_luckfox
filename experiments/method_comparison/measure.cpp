/** @file measure.cpp
 * @brief Одинаковый метрический интегратор для пяти измерителей переноса изображения.
 */
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <fstream>
#include <cstdio>
#include <string>

/** @brief Измеритель, подключаемый при сборке конкретной цели.
 * @param[in] a Опорный кадр. @param[in] b Выровненный текущий кадр.
 * @param[in] mask Общая валидная область. @param[in] variant Номер набора настроек.
 * @param[out] delta Смещение текстуры от a к b в пикселях малой копии. @return Достоверность.
 */
bool MOTION(const cv::Mat &a,const cv::Mat &b,const cv::Mat &mask,int variant,cv::Point2d &delta);

/** @brief Прогон без доступа к GPS. @param[in] argc Число аргументов.
 * @param[in] argv Кэш пар, файл метаданных, профиль (0–2 или 3–5 с подсказкой скорости), точное число кадров, выход CSV.
 * @return 0 при успешной записи ровно запрошенного числа измерений.
 */
int main(int argc,char **argv)
{
    if (argc!=6) return 1;
    cv::setNumThreads(1);
    cv::setRNGSeed(1);
    std::ifstream cache(argv[1],std::ios::binary), meta(argv[2]);
    const int profile=std::stoi(argv[3]), variant=profile%3, limit=std::stoi(argv[4]);
    FILE *out=fopen(argv[5],"w");
    if (!meta || !cache || !out || profile<0 || profile>5 || limit<1) return 2;
    fputs("frame,t,x_m,y_m,yaw_deg,mode,ms,method_ms,dx,dy\n",out);
    bool prev_ok=false;
    double x=0,y=0,last_time=NAN,velocity_time=NAN;
    cv::Point2d velocity;
    int consecutive=0;
    cv::Mat a(180,320,CV_8U),b(a.size(),CV_8U),mask(a.size(),CV_8U);
    for (int i=0;i<limit;++i) {
        int frame,init;
        double t,prior,yaw,k,pre_ms;
        std::string line;
        if (!std::getline(meta,line) || sscanf(line.c_str(),"%d,%lf,%d,%lf,%lf,%lf,%lf",
                &frame,&t,&init,&prior,&yaw,&k,&pre_ms)!=7) return 3;
        for (auto *m:{&a,&b,&mask})
            if (!cache.read(reinterpret_cast<char*>(m->data),m->total())) return 4;
        cv::Point2d delta;
        const int64 start=cv::getTickCount();
        const double c=cos(prior),s=sin(prior),dt=t-last_time;
        if (init || t-velocity_time>0.15) consecutive=0;
        bool ok=false;
        if (profile>=3 && !init && consecutive>=2 && dt>0) {
            // Скорость текстуры хранится в общих осях; подсказка нужна в осях последней опоры.
            const int hx=cvRound((c*velocity.x+s*velocity.y)*dt);
            const int hy=cvRound((-s*velocity.x+c*velocity.y)*dt);
            if ((hx || hy) && abs(hx)<=a.cols*0.4 && abs(hy)<=a.rows*0.4) {
                const cv::Matx23d warp(1,0,-hx,0,1,-hy);
                cv::Mat aligned,valid;
                cv::warpAffine(b,aligned,warp,b.size(),cv::INTER_NEAREST,cv::BORDER_REPLICATE);
                cv::warpAffine(mask,valid,warp,b.size(),cv::INTER_NEAREST,cv::BORDER_CONSTANT);
                cv::bitwise_and(valid,mask,valid);
                ok=MOTION(a,aligned,valid,variant,delta);
                if (ok) delta+=cv::Point2d(hx,hy);
            }
        }
        if (!ok && !init) ok=MOTION(a,b,mask,variant,delta);
        if (ok && !std::isfinite(delta.x+delta.y)) return 5;
        if (ok && prev_ok) {
            x-=(c*delta.x-s*delta.y)*k;
            y+=(s*delta.x+c*delta.y)*k;
        }
        const double ms=(cv::getTickCount()-start)*1000./cv::getTickFrequency();
        fprintf(out,"%d,%.9f,%.8f,%.8f,%.6f,%s,%.5f,%.5f,%.6f,%.6f\n",frame,t,x,y,yaw*180/CV_PI,
                init?"INIT":ok?"OK":"LOST",pre_ms+ms,ms,ok?delta.x:NAN,ok?delta.y:NAN);
        if (ok && dt>0) {
            const cv::Point2d measured((c*delta.x-s*delta.y)/dt,(s*delta.x+c*delta.y)/dt);
            velocity=consecutive>0 ? measured*0.7+velocity*0.3 : measured;
            velocity_time=t;
            ++consecutive;
        }
        prev_ok=ok; last_time=t;
    }
    return fclose(out)==0 ? 0:6;
}
