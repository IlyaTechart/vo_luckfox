/** @file peak_probe.cpp
 * @brief Проверяет зависимость пика локальной ФК от дробного сдвига.
 * Запуск desktop/build/peak_probe desktop/logs/five/16.y5 > desktop/logs/five/peak.csv.
 */
// Отдельная единица трансляции для доступа к той же внутренней phase_correlate.
#include "../src/vo_phase/phase_masked.cpp"
#include <cstdio>

/** @brief Измерить сдвиг одного окна с известным переносом и без подмены пикселей на границах.
 * @param patch Исходные пиксели с запасом вокруг окна. @param frame Номер экспозиции.
 * @param window Номер области. @param state Кэш окна Ханна.
 */
static void probe(const cv::Mat &patch,int frame,int window,MaskedPhaseState &state)
{
    const cv::Mat left=patch(PHASE_CENTER);
    for (int axis=0;axis<2;axis++) {
        for (int part=0;part<=8;part++) {
            const double shift=1+part/8.;
            const cv::Point2d target(axis ? 0 : shift,axis ? shift : 0);
            const cv::Matx23d map(1,0,PHASE_CENTER.x-target.x,0,1,PHASE_CENTER.y-target.y);
            cv::Mat right;
            cv::warpAffine(patch,right,map,left.size(),cv::INTER_CUBIC|cv::WARP_INVERSE_MAP);
            MaskedPhaseResult m;
            const bool sharp=phase_sharpness_ratio(left,right,{1,0})>=.7 &&
                             phase_sharpness_ratio(left,right,{0,1})>=.7;
            phase_correlate(left,right,1,1,state,m,0,true);
            const double err=cv::norm(m.delta-target);
            const bool ok=sharp && m.response>=.25 && m.psr>=8 && cv::norm(m.delta)<=4;
            printf("%d,%d,%d,%.3f,%.8f,%.8f,%d,%.8f\n",frame,window,axis,shift,m.response,err,ok,m.fine_weight);
        }
    }
}

/** @brief Взять по пять областей примерно раз в четыре секунды по всей записи.
 * @param argc Число аргументов. @param argv Имя файла Y с пятью вырезками.
 * @return Ноль при успешном завершении или код ошибки чтения.
 */
int main(int argc,char **argv)
{
    if (argc!=2) return 1;
    FILE *in=fopen(argv[1],"rb");
    if (!in) return 2;
    cv::setNumThreads(1);
    cv::Mat field(PHASE_PATCH.size(),CV_8U);
    const long size=field.total()*5;
    if (fseek(in,0,SEEK_END)) return 3;
    const long bytes=ftell(in);
    if (bytes<=0 || bytes%size) return 4;
    MaskedPhaseState state;
    puts("frame,window,axis,shift,peak,error,accepted,weight");
    for (long frame=0;frame<bytes/size;frame+=100) {
        if (fseek(in,frame*size,SEEK_SET)) return 5;
        for (int i=0;i<5;i++) {
            if (fread(field.data,field.total(),1,in)!=1) return 6;
            probe(field,frame,i,state);
        }
    }
    return fclose(in)!=0;
}
