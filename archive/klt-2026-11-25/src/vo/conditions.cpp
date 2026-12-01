/**
 * @file conditions.cpp
 * @brief Поток-анализатор условий съёмки: пока — оценка шума кадра (MAD), см. conditions.h.
 *
 * Поток не ускоряет счёт (у RV1106 одно ядро), а занимает время, когда процессор всё равно ждёт:
 * пока RVE считает KLT. Оценка — раз в COND_EVERY кадров по каждой COND_ROW_STEP-й строке квадратов 2×2,
 * сглаживается по времени (шум камеры меняется медленно, а отдельный кадр может обмануть: смаз гасит
 * шум, блики на воде добавляют «шума»).
 */
#include <stdlib.h>
#include <math.h>
#include <pthread.h>
#include <algorithm>
#include "conditions.h"

#define COND_EVERY    5     ///< оценивать раз в столько кадров (6 раз в секунду при 30 к/с)
#define COND_ROW_STEP 4     ///< брать каждую столько-ю строку квадратов 2×2 (дешевле, точности хватает)
#define COND_SMOOTH   0.8f  ///< сглаживание: σ = COND_SMOOTH·старая + (1 − COND_SMOOTH)·новая (~1 с)

static CondState       cs = { -1, -1, 0, 0 };                     ///< состояние для трекера
static pthread_t       cond_tid;                                   ///< поток-анализатор
static int             cond_thread_on = 0;                         ///< 1 — поток запущен
static pthread_mutex_t cond_mtx = PTHREAD_MUTEX_INITIALIZER;       ///< защищает задание ниже
static pthread_cond_t  cond_cv  = PTHREAD_COND_INITIALIZER;        ///< «будильник»: есть задание / готово
static int             job = 0;         ///< 0 — нет задания, 1 — поток считает, 2 — готово
static cv::Mat         job_img;         ///< кадр задания (ссылка на ту же память)
static float           job_noise;       ///< результат
static double          job_ms;          ///< время счёта, мс
static int             frame_no = 0;    ///< кадров с начала (для «раз в COND_EVERY»)

float cond_noise_mad(const cv::Mat &gray, int row_step)
{
    // Гистограмма |a − b − c + d| (0…510): медиана по ней — без сортировки сотни тысяч чисел.
    static unsigned hist[511];
    std::fill(hist, hist + 511, 0u);
    unsigned total = 0;
    int step = std::max(1, row_step) * 2;
    for (int y = 0; y + 1 < gray.rows; y += step) {
        const unsigned char *r0 = gray.ptr<unsigned char>(y), *r1 = gray.ptr<unsigned char>(y + 1);
        for (int x = 0; x + 1 < gray.cols; x += 2) {
            int d = (int)r0[x] - r0[x + 1] - r1[x] + r1[x + 1];
            hist[d < 0 ? -d : d]++;
            total++;
        }
    }
    if (!total) return -1;
    // Медиана: столбик, где сумма переходит половину, и доля внутри него (значения в столбике считаем
    // равномерно размазанными по [k − ½, k + ½]) — иначе при σ ~ 1 шаг ответа был бы слишком грубым.
    double half = total / 2.0, cum = 0;
    int k = 0;
    while (k < 510 && cum + hist[k] < half) cum += hist[k++];
    double med = hist[k] ? k - 0.5 + (half - cum) / hist[k] : k;
    if (med < 0) med = 0;
    return (float)(med / 2.0 / 0.6745);
}

/**
 * @brief Поток-анализатор: ждёт кадр, считает оценку, сообщает «готово».
 */
static void *cond_thread(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&cond_mtx);
    for (;;) {
        while (job != 1)
            pthread_cond_wait(&cond_cv, &cond_mtx);
        pthread_mutex_unlock(&cond_mtx);
        int64 t0 = cv::getTickCount();
        float n = cond_noise_mad(job_img, COND_ROW_STEP);       // долгое — без блокировки
        double ms = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
        pthread_mutex_lock(&cond_mtx);
        job_noise = n;
        job_ms = ms;
        job = 2;
        pthread_cond_broadcast(&cond_cv);
    }
    return NULL;
}

/**
 * @brief При выходе из программы: дождаться, пока поток досчитает (иначе он читает уже освобождённый кадр).
 */
static void cond_wait_exit(void)
{
    pthread_mutex_lock(&cond_mtx);
    while (job == 1)
        pthread_cond_wait(&cond_cv, &cond_mtx);
    pthread_mutex_unlock(&cond_mtx);
}

void cond_start(const cv::Mat &gray)
{
    if (frame_no++ % COND_EVERY != 0) return;
    if (!cond_thread_on) {
        if (pthread_create(&cond_tid, NULL, cond_thread, NULL) != 0) return;   // нет потока — нет оценки
        pthread_detach(cond_tid);
        atexit(cond_wait_exit);
        cond_thread_on = 1;
    }
    pthread_mutex_lock(&cond_mtx);
    job_img = gray;
    job = 1;
    pthread_cond_broadcast(&cond_cv);
    pthread_mutex_unlock(&cond_mtx);
}

void cond_finish(void)
{
    pthread_mutex_lock(&cond_mtx);
    if (job == 0) { pthread_mutex_unlock(&cond_mtx); return; }
    while (job != 2)
        pthread_cond_wait(&cond_cv, &cond_mtx);
    job = 0;
    job_img.release();
    float n = job_noise;
    cs.ms = job_ms;
    pthread_mutex_unlock(&cond_mtx);
    if (n < 0) return;
    cs.noise_raw = n;
    cs.noise = cs.n == 0 ? n : COND_SMOOTH * cs.noise + (1 - COND_SMOOTH) * n;
    cs.n++;
}

const CondState *cond_state(void)
{
    return &cs;
}
