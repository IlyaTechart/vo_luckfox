/** @file five_quality.inc
 * @brief Оценка боковых измерений ФК до объединения. Проверка через VO_WINDOW_LOG=1.
 */

/** @brief Ослабить малоинформативный сдвиг, сохранив возможность измерять малые движения.
 * @param gain Изменение NCC в центре окна. @return Вес от четверти до единицы.
 */
static double five_gain_weight(double gain)
{
    if (!std::isfinite(gain)) return .5;
    return gain>.005 ? 1. : gain<-.005 ? .25 : .5;
}

/** @brief Оценить сходство в центре окна и выигрыш относительно прогноза.
 * @param left Опорное окно 64×36. @param patch Текущее с полями.
 * @param shift Измеренный сдвиг. @param d Грубый прогноз.
 * @param[out] gain Изменение корреляции. @return Нормированная корреляция или NaN.
 */
static double five_local(const cv::Mat &left,const cv::Mat &patch,cv::Point2d shift,
                         cv::Point2d d,double &gain)
{
    const cv::Point2d mid(91.5,77.5);
    const cv::Mat sample=left(cv::Rect(8,6,48,24));
    const double score=five_score(sample,patch,mid+shift);
    gain=score-five_score(sample,patch,mid+d);
    return score;
}

/** @brief Сравнить локальный прогноз и грубый сдвиг на двух отдельных полосках.
 * @param h Опора. @param i Номер окна. @param first Матрица опоры.
 * @param back Обратный поворот камеры. @param flow Местный сдвиг в долях высоты.
 * @param coarse Грубый сдвиг в тех же единицах.
 * @return Средний выигрыш NCC или NaN при отсутствии подходящих полосок.
 */
static double five_audit(const FiveHistory &h,int i,const cv::Matx33d &first,
                         const cv::Matx33d &back,cv::Point2d flow,cv::Point2d coarse)
{
    double sum=0;
    int n=0;
    for (int side=0;side<2;side++) {
        const int offset=side ? 52 : -52;
        const auto pixel=cv::Point2d(959.5+offset,539.5)+cv::Point2d(five_offset[i]);
        const auto p=phase_horizontal_ray(first,pixel);
        const cv::Point2d mid(91.5+offset,77.5);
        const auto a=mid+five_predict(back,p,flow,pixel);
        const auto b=mid+five_predict(back,p,coarse,pixel);
        // Сравним только реальные пиксели, без продолжения изображения за пределы поля.
        if (!(a.x>=11.5 && b.x>=11.5 && a.x<=171.5 && b.x<=171.5 &&
              a.y>=9.5 && b.y>=9.5 && a.y<=145.5 && b.y<=145.5)) continue;
        const auto &ref=h.check[i][side];
        const double diff=five_score(ref,five_patch(i),a)-five_score(ref,five_patch(i),b);
        if (std::isfinite(diff)) { sum+=diff; n++; }
    }
    return n ? sum/n : NAN;
}
