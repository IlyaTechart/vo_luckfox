/** @file phase_buffer_probe.cpp
 * @brief ПК-эксперимент: соседняя пара против буфера пяти кадров, без изменения vo.
 * Сборка: cmake --build desktop/build --target phase_buffer_probe.
 * Запуск: phase_buffer_probe meta.csv result.csv < gray_960x540.raw; --self-test — известный сдвиг.
 * GPS не читается. Углы и время — из meta.csv. Размер фазы 64, порог 0,2.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <fstream>
#include <sstream>
#include <vector>
#include <deque>
#include <string>
#include <opencv2/opencv.hpp>
#include "phase_masked.h"
#include "phase_pyramid.h"
#include "ortho.h"

struct Sample {
    double t=0,h=NAN,roll=0,pitch=0,yaw=0; ///< Время, высота и углы в радианах.
    bool imu=false; ///< Доступны все три угла.
};
struct Entry {
    MaskedPhaseState image; ///< Маленькое изображение и ориентация опорного.
    Sample sample; ///< Метаданные опорного.
    cv::Point2d pose[3]; ///< Положение каждого варианта в момент кадра, метры.
    bool valid[3]={false,false,false}; ///< Положение обновлено измерением либо это начало.
    int index=0; ///< Порядковый номер кадра.
};
struct Result {
    cv::Point2d pose[3]; ///< Соседняя пара, восстановление, восстановление с проверкой.
    const char *status[3]={"INIT","INIT","INIT"}; ///< Статус каждой оценки.
    double response=0,long_response=0,error[2]={NAN,NAN}; ///< Отклики и невязки в малых пикселях.
    double base_ms=0,extra_ms=0; ///< Базовое вычисление и дополнительная работа буфера.
    int calls=0,age=0,reset=0; ///< Число сравнений, возраст выбранного опорного, сброс.
};
struct Experiment {
    std::deque<Entry> history; ///< Не более четырёх прошлых кадров плюс текущий на время шага.
    cv::Point2d pose[3]; ///< Текущие координаты трёх вариантов.
    cv::Point2d last_step; ///< Последнее принятое перемещение текстуры в малых пикселях.
    double last_dt=0,previous_t=-1,heading=0,yaw_offset=0; ///< Время и непрерывность курса.
    int index=0; ///< Счётчик для периодической проверки.
    bool previous_imu=false; ///< Доступность углов на предыдущем кадре.
};

/** @brief Время выполнения от отметки. @param tick отметка OpenCV @return миллисекунды. */
static double elapsed(double tick) { return (cv::getTickCount()-tick)*1000/cv::getTickFrequency(); }

/** @brief Перевести смещение текстуры в перемещение камеры в общих осях.
 * @param r результат фазы @param h высота @param focal фокус малой копии @return метры. */
static cv::Point2d ground_step(const MaskedPhaseResult &r,double h,double focal)
{
    double c=cos(r.reference_yaw),s=sin(r.reference_yaw);
    return cv::Point2d(-c*r.delta.x+s*r.delta.y,-s*r.delta.x-c*r.delta.y)*(h/focal);
}

/** @brief Один шаг трёх заранее заданных вариантов.
 * @param e состояние @param gray кадр @param a телеметрия @param focal фокус исходного кадра
 * @return координаты, статусы, вычислительная стоимость. */
static Result update(Experiment &e,const cv::Mat &gray,Sample a,double focal)
{
    Result out;int index=e.index++;
    for(int k=0;k<3;k++) out.pose[k]=e.pose[k];
    double begin=cv::getTickCount(),dt=a.t-e.previous_t;
    if(!std::isfinite(a.h)||a.h<=0||!std::isfinite(a.t)) {
        e.history.clear();e.previous_t=-1;e.last_dt=0;
        for(auto &s:out.status) s="NO_HEIGHT";
        out.reset=1;out.base_ms=elapsed(begin);return out;
    }
    bool reset=e.history.empty()||dt<=0||dt>.2||a.imu!=e.previous_imu;
    if(reset) { e.history.clear();e.last_dt=0;out.reset=1; }
    if(a.imu && reset) e.yaw_offset=e.heading-a.yaw;
    a.yaw=a.imu?a.yaw+e.yaw_offset:e.heading;
    e.heading=a.yaw;e.previous_t=a.t;e.previous_imu=a.imu;
    // Уменьшаем один раз; все проверки используют сохранённые маленькие копии.
    cv::Mat small;cv::resize(gray,small,cv::Size(64,cvRound(gray.rows*64./gray.cols)),0,0,cv::INTER_AREA);
    double f=focal*64./gray.cols;
    MaskedPhaseState current;
    if(!e.history.empty()) current=e.history.back().image;
    else masked_phase_init(current,64,.2,.5,.2,0);
    // State.previous изменяется через copyTo: отделяем память от сохранённого опорного.
    current.previous=current.previous.clone();
    MaskedPhaseResult near;
    masked_phase_update(current,small,f,a.imu,a.roll,a.pitch,a.yaw,near);
    out.calls=near.ready?1:0;out.response=near.response;
    cv::Point2d step=ground_step(near,a.h,f);
    out.base_ms=elapsed(begin);
    double extra_begin=cv::getTickCount();
    int selected=-1;
    if(near.ready && (!near.accepted || index%3==0)) {
        // Самый давний пригодный опорный; не сравниваем все пять изображений.
        for(size_t j=0;j+1<e.history.size();j++) {
            const Entry &ref=e.history[j];double age=a.t-ref.sample.t;
            double predicted=e.last_dt>0?cv::norm(e.last_step)*age/e.last_dt:0;
            if(age<=.2 && age>0 && fabs(a.h-ref.sample.h)<=.1*ref.sample.h &&
               predicted<=.25*small.rows && ref.valid[0]) {
                selected=j;break;
            }
        }
    }
    MaskedPhaseResult far;
    if(selected>=0) {
        MaskedPhaseState reference=e.history[selected].image;
        reference.previous=reference.previous.clone();
        masked_phase_update(reference,small,f,a.imu,a.roll,a.pitch,a.yaw,far);
        out.calls++;out.age=index-e.history[selected].index;out.long_response=far.response;
    }
    for(int k=0;k<3;k++) {
        out.status[k]=near.ready?(near.accepted?"OK":"LOST"):"INIT";
        cv::Point2d candidate=e.pose[k]+(near.accepted?step:cv::Point2d());
        if(k>0 && selected>=0 && far.accepted && e.history[selected].valid[k]) {
            // Координата от старого опорного, а не повторное сложение уже учтённого пути.
            cv::Point2d target=e.history[selected].pose[k]+ground_step(far,a.h,f);
            out.error[k-1]=cv::norm(target-candidate)*f/a.h;
            if(!near.accepted) { candidate=target;out.status[k]="RECOVER"; }
            else if(k==2 && out.error[k-1]>1.5+.2*cv::norm(far.delta)) {
                candidate=e.pose[k];out.status[k]="CONFLICT";
            }
        }
        e.pose[k]=candidate;out.pose[k]=candidate;
    }
    if(near.accepted && dt>0) {e.last_step=near.delta;e.last_dt=dt;}
    Entry saved;saved.image=current;saved.sample=a;saved.index=index;
    for(int k=0;k<3;k++) {
        saved.pose[k]=e.pose[k];
        saved.valid[k]=!strcmp(out.status[k],"INIT")||!strcmp(out.status[k],"OK")||!strcmp(out.status[k],"RECOVER");
    }
    e.history.push_back(saved);if(e.history.size()>4)e.history.pop_front();
    out.extra_ms=elapsed(extra_begin);return out;
}

/** @brief Проверка восстановления через плохой кадр и сбросов на известном движении.
 * @return 0 — проверки прошли. */
static int self_test()
{
    cv::Mat texture(540,1400,CV_8U);cv::RNG rng(12345);rng.fill(texture,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(texture,texture,cv::Size(),3);
    Experiment e;Result r;double f=960/(2*tan(20.6*CV_PI/360));
    for(int i=0;i<16;i++) {
        cv::Mat frame=texture(cv::Rect(i*15,0,960,540)).clone();
        if(i==7) frame.setTo(127);
        Sample s;s.t=i/30.;s.h=3;
        r=update(e,frame,s,f);
        if(i==8 && (strcmp(r.status[1],"RECOVER")||strcmp(r.status[2],"RECOVER"))) return 11;
        if(r.calls>2||e.history.size()>4) return 12;
    }
    double truth=225*3/f;
    printf("known shift: truth %.6f m baseline %.6f rescue %.6f checked %.6f\n",truth,r.pose[0].x,r.pose[1].x,r.pose[2].x);
    if(fabs(r.pose[1].x-truth)>3*3/f||fabs(r.pose[2].x-truth)>3*3/f) return 13;
    if(r.pose[1].x-r.pose[0].x<20*3/f) return 14;
    cv::Point2d before=r.pose[1];Sample s;s.t=1;s.h=3;
    r=update(e,texture(cv::Rect(225,0,960,540)),s,f);
    if(strcmp(r.status[1],"INIT")||cv::norm(r.pose[1]-before)>1e-9) return 15;
    s.t+=1./30;s.imu=true;r=update(e,texture(cv::Rect(225,0,960,540)),s,f);
    if(strcmp(r.status[1],"INIT")) return 16;
    s.h=NAN;s.t+=1./30;r=update(e,texture(cv::Rect(225,0,960,540)),s,f);
    if(strcmp(r.status[1],"NO_HEIGHT")||!e.history.empty()) return 17;
    puts("buffer self-test passed");return 0;
}

/** @brief Проверить знак сдвига, обработку прогноза и потерю IMU в ортопроекции.
 * @return Ноль при выполнении всех проверок.
 */
static int ortho_self_test()
{
    // При известном переносе знак должен сохраняться, а подсказка учитывается один раз.
    MaskedPhaseState ortho;
    masked_phase_init(ortho,128,.2,.5,.2,0);
    klt_lens_parse("1440,1440,959.5,539.5,0,0,0,0,0",phase_ortho_lens);
    cv::Mat ortho_texture(180,320,CV_8U), moved;
    cv::RNG(17).fill(ortho_texture,cv::RNG::UNIFORM,0,255);
    cv::resize(ortho_texture,ortho_texture,{640,360},0,0,cv::INTER_LINEAR);
    cv::warpAffine(ortho_texture,moved,cv::Matx23d(1,0,-10,0,1,15),ortho_texture.size());
    MaskedPhaseResult check;
    masked_phase_update(ortho,ortho_texture,480,1,0,0,0,check,0,{},{});
    masked_phase_update(ortho,moved,480,1,0,0,0,check,0,{-8,12},{});
    if (!check.accepted || cv::norm(check.delta-cv::Point2d(-10,15))>2) return 1;
    masked_phase_update(ortho,moved,480,0,0,0,0,check,0,{},{});
    if (check.ready || check.accepted) return 1;

    // Один пиксель копии 128×72 равен половине шага ортосетки.
    // У случайной текстуры много деталей мельче сетки. Проверяем, что
    // неточная подсказка не подменяет измерение, а опора остаётся исходной.
    MaskedPhaseState fine;
    masked_phase_init(fine,64,.2,.5,.2,0);
    cv::Mat noise(72,130,CV_8U);
    cv::RNG(73).fill(noise,cv::RNG::UNIFORM,0,256);
    for (int i=0; i<3; ++i) {
        const cv::Mat input=noise(cv::Rect(i,0,128,72));
        const cv::Point2d hint(i==1 ? -10 : 0,0);
        masked_phase_update(fine,{},1440,1,0,0,0,check,1,hint,{},input,{1920,1080});
        if (cv::norm(fine.previous,input,cv::NORM_INF)!=0) return 2;
        if (!i) continue;
        if (!check.accepted || check.previous.type()!=CV_8U || check.aligned.type()!=CV_8U ||
            cv::norm(check.delta-cv::Point2d(-15,0))>2) return 3;
    }
    return 0;
}

/** @brief Проверить карту обычной ФК по calib3d и сдвиг искусственно искажённой текстуры.
 * @return Ноль при совпадении геометрии и восстановлении движения без IMU.
 */
static int undistort_self_test()
{
    const cv::Size size(64,36), full(1920,1080);
    const double scale = 30, focal = 1440;
    klt_lens_parse("1450,1440,930,610,-.387,.120,-.0019,-.0017,0",phase_rectify_lens);
    const cv::Matx33d camera(1450/scale,0,930.5/scale-.5,
                             0,1440/scale,610.5/scale-.5,0,0,1);
    const cv::Vec<double,5> distortion(-.387,.120,-.0019,-.0017,0);
    const cv::Matx33d output(focal/scale,0,32,0,focal/scale,18,0,0,1);
    cv::Mat expected_map, unused;
    cv::initUndistortRectifyMap(camera,distortion,cv::Mat(),output,size,CV_32FC2,expected_map,unused);

    // Обратное преобразование OpenCV независимо имитирует съёмку плоской текстуры объективом.
    cv::Mat pixels(size,CV_32FC2), rays;
    for (int y=0; y<size.height; ++y)
        for (int x=0; x<size.width; ++x) pixels.at<cv::Vec2f>(y,x) = {float(x),float(y)};
    cv::undistortPoints(pixels.reshape(2,1),rays,camera,distortion,cv::noArray(),output);
    cv::Mat raw_map = rays.reshape(2,size.height) + cv::Scalar(64,36);
    cv::Mat texture(108,192,CV_8U), raw, moved;
    cv::RNG(177).fill(texture,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(texture,texture,{3,3},.7);
    cv::remap(texture,raw,raw_map,cv::Mat(),cv::INTER_LINEAR);
    cv::remap(texture,moved,raw_map-cv::Scalar(3,-2),cv::Mat(),cv::INTER_LINEAR);

    MaskedPhaseState state;
    MaskedPhaseResult result;
    masked_phase_init(state,64,.2,.5,.2,0);
    masked_phase_update(state,{},focal,0,0,0,0,result,0,{},{},raw,full);
    const double map_error=cv::norm(expected_map,state.rectify_map,cv::NORM_INF,state.rectify_valid);
    if (map_error>1e-4) return 1;
    cv::Mat expected;
    cv::remap(raw,expected,expected_map,cv::Mat(),cv::INTER_LINEAR);
    if (cv::norm(expected,state.previous,cv::NORM_INF,state.rectify_valid)>1) return 2;
    masked_phase_update(state,{},focal,0,0,0,0,result,1,{},{},moved,full);
    if (!result.accepted || result.roi.empty() ||
        cv::countNonZero(result.mask(result.roi))!=result.roi.area()) return 3;
    const cv::Point2d measured=result.delta/scale;
    printf("phase undistort 64x36: map error %.8f px, texture (3,-2) -> (%.3f,%.3f) px\n",
           map_error,measured.x,measured.y);
    return cv::norm(measured-cv::Point2d(3,-2))<.35 ? 0 : 4;
}

/** @brief Сверить вход ФК из очереди с обработкой полного кадра при том же прогнозе и пятне.
 * @return Ноль при совпадении изображений, решений и сдвигов для всех трёх режимов.
 */
static int prepared_self_test()
{
    // Проверяем и шаг строки DMA, и границы округления сумм 15×15.
    cv::Mat storage(1080,1952,CV_8UC1), expected, actual;
    cv::Mat input=storage(cv::Rect(1,0,1920,1080));
    cv::RNG(17).fill(input,cv::RNG::UNIFORM,0,256);
    input(cv::Rect(0,0,15,15)).setTo(255);
    input(cv::Rect(15,0,15,15)).setTo(0);
    for (const cv::Size size : {cv::Size(128,72),cv::Size(256,144)}) {
        cv::resize(input,expected,size,0,0,cv::INTER_AREA);
        phase_resize_area(input,actual,size);
        if (cv::norm(expected,actual,cv::NORM_INF)!=0) return 5;
    }
    cv::Mat texture(360,720,CV_8UC1);
    cv::RNG(42).fill(texture,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(texture,texture,{},2);
    const cv::Size full(640,360);
    const cv::Rect spot(423,235,23,17);
    for (int mode=0; mode<3; ++mode) {
        const bool ortho = mode==2;
        if (mode) klt_lens_parse("1450,1440,930,610,-.387,.120,-.0019,-.0017,0",phase_rectify_lens);
        if (ortho) klt_lens_parse("1440,1440,959.5,539.5,0,0,0,0,0",phase_ortho_lens);
        MaskedPhaseState direct,queued;
        masked_phase_init(direct,64,.2,.5,.2,0);
        masked_phase_init(queued,64,.2,.5,.2,0);
        cv::Mat copy;
        const cv::Size size=phase_source_size(full,64);
        if (size!=(ortho?cv::Size(128,72):cv::Size(64,36))) return 1;
        for (int i=0;i<4;i++) {
            cv::Mat frame=texture(cv::Rect(10*i,0,full.width,full.height));
            cv::resize(frame,copy,size,0,0,cv::INTER_AREA);
            cv::Mat saved=copy.clone();
            MaskedPhaseResult a,b;
            masked_phase_update(direct,frame,480,1,.05,-.07,.03,a,1,{-8,0},spot);
            masked_phase_update(queued,{},480,1,.05,-.07,.03,b,1,{-8,0},spot,copy,full);
            if (cv::norm(copy,saved,cv::NORM_INF)!=0 || a.ready!=b.ready || a.accepted!=b.accepted) return 2;
            if (i && (!a.accepted || cv::norm(a.delta-b.delta)>1e-8 ||
                      cv::norm(a.previous,b.previous,cv::NORM_INF)!=0 ||
                      cv::norm(a.aligned,b.aligned,cv::NORM_INF)!=0)) return 3;
        }
    }
    return 0;
}

/** @brief Проверить остаточный сдвиг и сохранение первого измерения при отбраковке.
 * @return Ноль при прохождении всех проверок границ и качества.
 */
static int pyramid_self_test()
{
    klt_lens_parse("1440,1440,960,540,0,0,0,0,0",phase_ortho_lens);
    PhasePyramid state;
    // Шаг строки больше ширины области, как при чтении прямо из кадра камеры.
    cv::Mat full(1080,1920,CV_8UC1);
    cv::Mat patch=full(PHASE_PATCH);
    cv::RNG(117).fill(patch,cv::RNG::UNIFORM,0,180);
    const cv::Matx33d r=cv::Matx33d::eye();
    MaskedPhaseResult step;
    step.response=.7;
    for (const cv::Point move : {cv::Point(2,0),{4,0},{10,0},{-60,0},{0,60},{0,-60},{8,-2}}) {
        state.previous=patch(PHASE_CENTER+move).clone();
        step.delta=cv::Point2d(move)*.995;
        if (!phase_refine(state,patch,{},r,r,1440,step) || cv::norm(step.delta-cv::Point2d(move))>.001)
            return 1;
    }
    // Остаток одного пикселя нужно добавить к прогнозу ровно один раз.
    const cv::Point2d predicted(9,0);
    step.delta=predicted;
    state.previous=patch(PHASE_CENTER+cv::Point(10,0)).clone();
    if (!phase_refine(state,patch,{},r,r,1440,step) || cv::norm(step.delta-cv::Point2d(10,0))>.1)
        return 2;
    step.delta=predicted;
    const cv::Rect spot(960,540,2,2);
    if (phase_refine(state,patch,spot,r,r,1440,step)) return 3;
    state.spot=spot;
    if (phase_refine(state,patch,{},r,r,1440,step)) return 4;
    state.spot={};
    if (phase_refine(state,{}, {},r,r,1440,step)) return 5;
    cv::Mat blurred;
    cv::blur(patch,blurred,{17,1});
    if (phase_refine(state,blurred,{},r,r,1440,step)) return 6;
    state.previous=patch(PHASE_CENTER+cv::Point(15,0)).clone();
    if (phase_refine(state,patch,{},r,r,1440,step) || step.delta!=predicted) return 7;
    step.delta={61,0};
    if (phase_refine(state,patch,{},r,r,1440,step) || step.delta!=cv::Point2d(61,0)) return 8;
    return 0;
}

/** @brief Прочитать серый поток и метаданные; записать все варианты в один CSV.
 * @param argc число аргументов @param argv meta.csv result.csv @return код завершения. */
int main(int argc,char **argv)
{
    cv::setNumThreads(1);
    if(argc==2 && !strcmp(argv[1],"--pyramid-test"))return pyramid_self_test();
    if(argc==2 && !strcmp(argv[1],"--prepared-test"))return prepared_self_test();
    if(argc==2 && !strcmp(argv[1],"--undistort-test"))return undistort_self_test();
    if(argc==2 && !strcmp(argv[1],"--ortho-test"))return ortho_self_test();
    if(argc==2 && !strcmp(argv[1],"--self-test"))return self_test();
    if(argc!=3)return 1;
    std::ifstream meta(argv[1]);FILE *out=fopen(argv[2],"w");if(!meta||!out)return 2;
    fprintf(out,"index,t,height,base_x,base_y,base_status,rescue_x,rescue_y,rescue_status,checked_x,checked_y,checked_status,response,long_response,ref_age,rescue_error_px,checked_error_px,calls,base_ms,extra_ms\n");
    std::string line;std::getline(meta,line);Experiment e;int index=0;
    cv::Mat gray(540,960,CV_8U);double yaw=0,previous_yaw=NAN;
    while(std::getline(meta,line)) {
        std::stringstream fields(line);std::string field;std::vector<double> v;
        while(std::getline(fields,field,','))v.push_back(field.empty()?NAN:atof(field.c_str()));
        if(v.size()<5||fread(gray.data,1,gray.total(),stdin)!=gray.total())return 3;
        Sample s;s.t=v[0];s.h=std::isfinite(v[4])&&v[4]+.3>0?v[4]+.3:NAN;
        if(std::isfinite(v[2])) {
            double a=v[2]*CV_PI/180;if(std::isfinite(previous_yaw))yaw+=std::remainder(a-previous_yaw,2*CV_PI);previous_yaw=a;
        }
        s.imu=std::isfinite(v[1])&&std::isfinite(v[2])&&std::isfinite(v[3]);
        s.roll=s.imu?v[1]*CV_PI/180:0;s.pitch=s.imu?v[3]*CV_PI/180:0;s.yaw=yaw;
        Result r=update(e,gray,s,960/(2*tan(20.6*CV_PI/360)));
        fprintf(out,"%d,%.6f,%.5f",index++,s.t,s.h);
        for(int k=0;k<3;k++)fprintf(out,",%.8f,%.8f,%s",std::isfinite(s.h)?r.pose[k].x:NAN,std::isfinite(s.h)?r.pose[k].y:NAN,r.status[k]);
        fprintf(out,",%.6f,%.6f,%d,%.5f,%.5f,%d,%.6f,%.6f\n",r.response,r.long_response,r.age,r.error[0],r.error[1],r.calls,r.base_ms,r.extra_ms);
    }
    fclose(out);return index>0?0:4;
}
