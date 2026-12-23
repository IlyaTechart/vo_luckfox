/** @file five_check.inc
 * @brief Проверка модели движения на отдельных пикселях. Включается в five.inc для повтора на ПК.
 */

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
 * @param left Опорная текстура. @param patch Новая область с полями.
 * @param center Центр выборки. @return Корреляция яркостей или NaN для слабой текстуры.
 */
static double five_score(const cv::Mat &left,const cv::Mat &patch,cv::Point2d center)
{
    const cv::Rect roi(0,0,left.cols,left.rows);
    cv::Mat current;
    cv::getRectSubPix(patch,roi.size(),cv::Point2f(center),current,CV_32F);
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

/** @brief Найти согласие модели с независимой от окон ФК текстурой.
 * @param first Первая ориентация. @param back Обратный поворот второй камеры.
 * @param focal Фокус сетки. @param history Контрольные полоски опоры.
 * @param spot Текущая засветка. @param model Кандидаты, первый является исходным.
 * @param count Число кандидатов, максимум пять.
 * @return Индекс подтверждённого решения, ноль при нехватке текстуры.
 */
static int five_validate(const cv::Matx33d &first,const cv::Matx33d &back,double focal,
                         const FiveHistory &history,cv::Rect spot,const FiveFit *model,int count)
{
    if (count<2 || count>5) return 0;
    double gain[5]={};
    int votes[5]={},seen=0;
    for (int i=0;i<5;i++) {
        const cv::Rect area=PHASE_PATCH+five_offset[i];
        if (!(area&history.spot).empty() || !(area&spot).empty()) continue;
        const cv::Mat patch=five_patch(i);
        double improvement[5]={};
        int usable=0;
        for (int side=0;side<2;side++) {
            const int offset=side ? 52 : -52;
            const cv::Point2d pixel=cv::Point2d(959.5+offset,539.5)+cv::Point2d(five_offset[i]);
            const cv::Point2d p=phase_horizontal_ray(first,pixel);
            double score[5];
            int k=0;
            for (;k<count;k++) {
                // В контрольной точке учитываем также предсказанный поворот и расширение.
                const auto &m=model[k];
                const auto v=m.delta/focal+five_turn(p)*m.spin+p*m.scale;
                const auto d=five_predict(back,p,v,pixel);
                const cv::Point2d center(91.5+offset+d.x,77.5+d.y);
                // Для всех кандидатов используем одну опору без экстраполяции границ.
                if (!(center.x>=11.5 && center.x<=171.5 && center.y>=9.5 && center.y<=145.5)) break;
                score[k]=five_score(history.check[i][side],patch,center);
                if (!std::isfinite(score[k])) break;
            }
            if (k!=count) continue;
            for (k=1;k<count;k++) improvement[k]+=score[k]-score[0];
            usable++;
        }
        // Две полосы одного окна вместе дают один голос.
        if (!usable) continue;
        seen++;
        for (int k=1;k<count;k++) {
            const double delta=improvement[k]/usable;
            gain[k]+=std::clamp(delta,-.05,.05);
            votes[k]+=delta>.005;
        }
    }
    int best=0;
    for (int k=1;k<count;k++)
        if (votes[k]>=2 && votes[k]*2>seen && gain[k]>gain[best]) best=k;
    return best;
}
