/**
 * @file tracker.cpp
 * @brief Общий диспетчер KLT/фазы и путь; ниже описана ветка KLT от опорного кадра.
 *
 * Схема «от опорного кадра». Один кадр запоминается как опорный, на нём — точки. Каждый новый
 * кадр сравнивается не с прошлым, а с опорным: KLT ищет точки опорного кадра в новом, RANSAC
 * находит движение «опорный → текущий» M. Путь = положение в момент опорного кадра + M.
 * Пока камера лежит, опорный не меняется и путь стоит: шуму каждого кадра не во что копиться
 * (во схеме «от кадра к кадру» 30 маленьких ошибок в секунду складывались в уход пути).
 * Ошибка добавляется только при смене опорного кадра — раз в десятки кадров.
 *
 * Новый опорный кадр берётся (из текущего, только надёжного), когда:
 *  - согласных точек осталось меньше половины от того, что было, или меньше min_keep;
 *  - согласные покрывают мало ячеек сетки;
 *  - картинка ушла далеко (сдвиг > shift_frac ширины) или повернулась больше rot_max_deg
 *    (RVE получает подсказку только как общий сдвиг; при большом повороте края кадра
 *    смещаются иначе, и KLT их не находит).
 * Согласные точки переходят в новый опорный кадр, недостающие добираются по сетке.
 *
 * Точки живут, пока жив опорный кадр. Точка, которую KLT не нашёл или RANSAC счёл несогласной,
 * получает «промах», но выбрасывается только после MISS_MAX промахов подряд (на надёжных кадрах):
 * случайная ошибка не выкидывает хорошую точку. Новые точки ставятся на ОПОРНОМ кадре (он хранится),
 * в ячейках, которые ещё видны в текущем кадре, — не больше 3 ячеек за кадр.
 *
 * Плохой кадр (смаз, мало точек) опорный не портит: следующий хороший кадр снова сравнивается с
 * опорным и даёт всё движение сразу — ничего не теряется. На время плохих кадров путь идёт по
 * прогнозу (модель постоянной скорости, PRED, не дольше PRED_MAX кадров и только если скорости
 * верим), иначе стоит (LOST). Если плохих кадров подряд больше BAD_MAX — опорный кадр начинается
 * заново с текущего (движение за это время теряется).
 *
 * Поиск новых точек в отдельном потоке (fill_async). KLT на RVE длится ~20 мс, и всё это время
 * программа спит в ожидании RVE — процессор свободен. Поэтому в конце кадра N задание «найди точки
 * на опорном кадре» отдаётся фоновому потоку, а результат забирается в кадре N+1 после KLT. Так
 * можно, потому что точки ставятся на ОПОРНОМ кадре, а он не меняется: точка, найденная на кадр
 * позже, всё равно ищется «от опорного» на каждом следующем кадре. Результат забирается всегда в
 * одном и том же месте (с ожиданием, если поток не успел) — поэтому прогоны на ПК повторяемы.
 * Сразу после смены опорного кадра и когда точек мало (< min_keep) точки ищутся как раньше, без
 * потока: они нужны немедленно (на бедной текстуре задержка на кадр заметно ухудшала результат).
 *
 * Автоподстройка порогов поиска (auto_tune): раз в AT_EVERY кадров по числу согласных точек меняются
 * feig (нижний порог силы угла) и detect_w (ширина копии для поиска) — мало точек: искать смелее,
 * много: вернуться к дешёвым настройкам; новые точки не приживаются — порог в шуме, feig вверх.
 * Аварийная подстройка (emergency_fill): если на опорном кадре после поиска меньше AT_EMERG точек
 * (старт над водой, песок), ждать десятки кадров нельзя — сразу feig до нижнего предела, при нужде
 * detect_w до верхнего, и поиск заново по всем ячейкам в этом же кадре.
 *
 * Не терять движение при потере. Плохой кадр, на котором грубая оценка (ниже) получилась, —
 * это измерение, хоть и грубее: путь идёт по ней (PRED), а не по прогнозу. Когда прогноз
 * исчерпан (PRED_MAX) и кадр LOST, путь не стоит, а идёт по последней надёжной скорости (и курсу
 * гироскопа) ещё DR_MAX кадров — «счисление»: самолёт не останавливается, а при сбросе опорного
 * кадра (BAD_MAX) новый начинается с этого счислимого места, и пройденное за потерю не пропадает.
 *
 * Прогноз — ещё и подсказка для KLT: ищем точки там, где они должны оказаться (M прошлого кадра
 * + скорость × время кадра). KLT остаётся найти только ошибку прогноза.
 *
 * Грубая оценка (coarse). Когда хорошей подсказки нет (прошлый кадр плохой или скорости не верим),
 * сначала движение оценивается по маленьким копиям кадров ×1/6 (320×180, RGA + RVE, ~3 мс): сдвиг
 * 100 px полного кадра там всего ~17 px — KLT его ловит. Найденное грубое движение становится
 * подсказкой для точного KLT на полном кадре. Так трекинг восстанавливается после смаза или рывка.
 *
 * Гироскоп (IMU), если есть (tracker_update(..., imu) и tracker_set_focal()):
 *  - наклон убирается «выравниванием» точек: зная крен и тангаж камеры, каждую точку можно
 *    пересчитать так, будто камера смотрела строго вниз (гомография K·R·K⁻¹; для поворота камеры
 *    она точная и не зависит от высоты). RANSAC считает движение по выровненным точкам опорного
 *    и текущего кадров — ложный сдвиг картинки от крена (f·tg крена) в путь не попадает;
 *  - подсказка KLT учитывает и наклон текущего кадра, и поворот курса по гироскопу;
 *  - при потере трекинга (LOST) курс продолжается по гироскопу — разворот на вираже не теряется.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>
#include <vector>
#include <algorithm>
#include <opencv2/video.hpp>
#include "tracker.h"
#include "sensor_filter.h"
#include <limits>
#include "phase_masked.h"
#include "feature_grid.h"
#include "conditions.h"
#include "rve_lk.h"
#include "rga_prep.h"

#define BASE_W      320     ///< ширина кадра, для которой заданы расстояния ниже
#define WIN         21      ///< окно KLT для OpenCV, пикселей (у RVE окно своё, фиксированное)
#define LEVELS      3       ///< уровней пирамиды KLT для OpenCV
#define BORDER      12      ///< точка ближе к краю (пикселей кадра 320×180) считается ушедшей
#define RANSAC_THR  0.33f   ///< порог согласия RANSAC (пикселей кадра 320×180): 2 px на 1920×1080
#define MIN_INLIERS 8       ///< меньше согласных точек — кадр ненадёжен
#define MIN_CELLS   4       ///< согласные точки должны покрывать хотя бы столько ячеек сетки
#define TRAIL_LEN   30      ///< длина хвоста точки на картинке, кадров (1 секунда)
#define PRED_MAX    5       ///< не дольше стольких кадров подряд идти по прогнозу (~0,17 с)
#define OK_RUN_MIN  3       ///< скорости верим, только если до этого было столько надёжных кадров подряд
#define V_SMOOTH    0.5     ///< сглаживание скорости: v = V_SMOOTH·старая + (1 − V_SMOOTH)·новая
#define DT_DEFAULT  (1.0 / 30)  ///< время кадра, если меток времени ещё нет (первый кадр)
#define DT_MAX      0.2     ///< больший промежуток между кадрами — прогнозу не верим
#define MISS_MAX    3       ///< выбросить точку после стольких промахов подряд (на надёжных кадрах)
#define COARSE      6       ///< во сколько раз меньше копия кадра для грубой оценки
#define BAD_MAX     15      ///< столько плохих кадров подряд — опорный кадр начинается заново (0,5 с)
#define AT_EVERY    10      ///< автоподстройка: решение раз в столько кадров (~0,3 с)
#define AT_LOW      80      ///< согласных точек меньше — искать точки «смелее» (feig ниже, потом fdw больше)
#define AT_HIGH     150     ///< согласных больше — вернуться к дешёвым настройкам (fdw меньше, потом feig выше)
#define AT_FEIG_DIV 5       ///< feig не ниже заданного / AT_FEIG_DIV
#define AT_FEIG_STEP 0.8f   ///< шаг feig (умножение)
#define AT_FDW_MUL  2       ///< detect_w не больше заданного × AT_FDW_MUL
#define AT_UNSEEN   0.5f    ///< больше этой доли новых точек «не прижилась» — порог в шуме, feig выше
#define AT_EMERG    30      ///< аварийная подстройка: на опорном кадре точек меньше — сразу пороги до предела
#define AT_EMERG_EVERY 15   ///< …и не чаще раза в столько кадров (полный поиск дорогой)
#define DR_MAX      60      ///< при потере путь идёт по последней скорости не дольше стольких кадров (2 с), потом стоит

/**
 * @brief Точка опорного кадра.
 */
struct RefPoint {
    int         id;                 ///< постоянный номер точки (растёт с каждой новой; для журнала points.bin)
    cv::Point2f p;                  ///< где точка на опорном кадре (не меняется)
    cv::Point2f q;                  ///< где она на текущем кадре (найдена или по оценке движения)
    int         miss;               ///< промахов подряд (не найдена или несогласна)
    int         found;              ///< 1 — на этом кадре KLT её нашёл (для рисования)
    int         inl;                ///< 1 — на этом кадре согласна с движением (для рисования)
    int         seen;               ///< 1 — хоть раз была найдена и согласна (иначе — «не прижилась»)
    std::vector<cv::Point2f> trail; ///< хвост: последние положения q (для рисования)
};

static RveLk       *lk_full = NULL;         ///< KLT на RVE для кадра алгоритма (NULL — OpenCV)
static cv::Rect current_spot, reference_spot; ///< Области M01 в координатах исходных кадров KLT.

/** @brief Пересекает ли окно слежения маску M01.
 * @param[in] spot Засветка опорного или текущего кадра. @param[in] p Центр окна.
 * @param[in] pad Запас в пикселях исходного кадра. @return true при пересечении.
 */
static bool spot_hit(cv::Rect spot, cv::Point2f p, int pad)
{
    return !spot.empty() && p.x >= spot.x-pad && p.x < spot.br().x+pad &&
           p.y >= spot.y-pad && p.y < spot.br().y+pad;
}

static RveLk       *lk_small = NULL;        ///< KLT на RVE для маленьких копий ×1/COARSE (NULL — OpenCV)
static int          ref_small_ok = 0;       ///< 1 — маленькая копия опорного кадра уже сделана
static cv::Mat      ref_small_cpu;          ///< маленькая копия опорного кадра (режим -cpu)
static cv::Mat      ref;                    ///< опорный кадр (ссылка на ячейку RVE или копия)
static int          ref_slot = -1;          ///< ячейка RVE с опорным кадром (-1 — нет)
static std::vector<RefPoint> rp;            ///< точки опорного кадра
static int          next_pt_id = 0;         ///< номер для следующей новой точки (RefPoint.id)
static int          ref_n_max = 0;          ///< больше всего СОГЛАСНЫХ точек, какое было у этого опорного кадра
                                            ///<     (новые, ещё не найденные точки не считаются)
static int          ref_cells_max = 0;      ///< больше всего покрытых ячеек у этого опорного кадра
static double       ref_X, ref_Y, ref_psi;  ///< положение и курс камеры в момент опорного кадра
static Motion       m_rc = {};              ///< оценка движения «опорный → последний кадр»
static Motion       m_meas = {};            ///< последнее ИЗМЕРЕННОЕ движение «опорный → кадр» (для скорости)
static double       t_meas = -1;            ///< время кадра, на котором оно измерено
static int          bad_run = 0;            ///< плохих (не OK) кадров подряд
static TrackerState st;                     ///< результат и счётчики
static double       t_prev = -1;            ///< время прошлого кадра, с (-1 — ещё не было)
static int          have_v = 0;             ///< 1 — скорость посчитана (был хотя бы один надёжный кадр)
static int          ok_run = 0;             ///< сколько надёжных кадров подряд
static int          v_trusted = 0;          ///< 1 — скорости можно верить (было ≥ OK_RUN_MIN надёжных кадров подряд):
                                            ///<     только тогда прогноз идёт в путь и в подсказку KLT
static int          dr_on = 0;             ///< 1 — идёт счисление: кадры LOST, путь по скорости до потери
static int          dr_run = 0;             ///< сколько кадров уже идёт счисление
static double       dr_vx, dr_vy, dr_vth;   ///< скорость картинки на момент потери (px/с, рад/с)
static TrackerParams tp_ = { 1.5f, 50, 0.25f, 0, 1, 1, 0 };    ///< настройки (см. TrackerParams): поворот 1,5°,
                                                        ///<     50 точек, ¼ ширины, поиск в фоне, автоподстройка
static double       focal = 0;              ///< фокусное расстояние камеры, пикселей кадра алгоритма (0 — неизвестно)
static cv::Point2f  ctr;                    ///< центр кадра (вокруг него поворот; главная точка камеры)
static int          imu_on = 0;             ///< 1 — на этом кадре есть углы IMU и опорный снят с ними
static int          ref_has_imu = 0;        ///< 1 — у опорного кадра известны углы IMU
static ImuSample    imu_cur = {}, imu_ref = {};     ///< углы IMU сейчас и в момент опорного кадра
static cv::Matx33d  L_cur, L_ref, U_cur;    ///< выравнивание текущего и опорного кадров, обратное к текущему

/**
 * @brief Сначала движение a, потом b. Модель движения: q = c + R(θ)·(p − c) + t.
 * @return движение-сумма: θ = θa + θb, t = R(θb)·ta + tb
 */
static Motion compose(const Motion &a, const Motion &b)
{
    Motion r = {};
    float cs = cosf(b.theta), sn = sinf(b.theta);
    r.theta = a.theta + b.theta;
    r.dx = cs * a.dx - sn * a.dy + b.dx;
    r.dy = sn * a.dx + cs * a.dy + b.dy;
    return r;
}

/**
 * @brief Обратное движение (возвращает картинку назад): θ' = −θ, t' = −R(−θ)·t.
 */
static Motion inverse(const Motion &a)
{
    Motion r = {};
    float cs = cosf(a.theta), sn = sinf(a.theta);
    r.theta = -a.theta;
    r.dx = -(cs * a.dx + sn * a.dy);
    r.dy = -(-sn * a.dx + cs * a.dy);
    return r;
}

/**
 * @brief Куда движение m переносит точку p (c — центр кадра, вокруг него поворот).
 */
static cv::Point2f apply(const Motion &m, cv::Point2f p, cv::Point2f c)
{
    float cs = cosf(m.theta), sn = sinf(m.theta);
    cv::Point2f d = p - c;
    return c + cv::Point2f(cs * d.x - sn * d.y + m.dx, sn * d.x + cs * d.y + m.dy);
}

/**
 * @brief Гомография «выравнивания»: пиксель наклонённой камеры → пиксель камеры, смотрящей строго вниз.
 *
 * Луч пикселя d = K⁻¹·(u, v, 1) поворачивается на наклон камеры R = Ry(тангаж)·Rx(крен) (оси камеры:
 * x — вправо по кадру, y — вниз, z — к земле) и снова проецируется: K·R·K⁻¹.
 */
static cv::Matx33d tilt_homography(double roll, double pitch)
{
    double cr = cos(roll), sr = sin(roll), cp = cos(pitch), sp = sin(pitch);
    cv::Matx33d Rx(1, 0, 0, 0, cr, -sr, 0, sr, cr), Ry(cp, 0, sp, 0, 1, 0, -sp, 0, cp);
    cv::Matx33d K(focal, 0, ctr.x, 0, focal, ctr.y, 0, 0, 1);
    cv::Matx33d Kinv(1 / focal, 0, -ctr.x / focal, 0, 1 / focal, -ctr.y / focal, 0, 0, 1);
    return K * Ry * Rx * Kinv;
}

/**
 * @brief Применить гомографию H к точке p.
 */
static cv::Point2f hmap(const cv::Matx33d &H, cv::Point2f p)
{
    cv::Vec3d v = H * cv::Vec3d(p.x, p.y, 1);
    return cv::Point2f((float)(v[0] / v[2]), (float)(v[1] / v[2]));
}

/// Точка опорного кадра → «вид строго вниз» (без IMU — как есть).
static cv::Point2f lvl_ref(cv::Point2f p) { return imu_on ? hmap(L_ref, p) : p; }
/// Точка текущего кадра → «вид строго вниз».
static cv::Point2f lvl_cur(cv::Point2f p) { return imu_on ? hmap(L_cur, p) : p; }

/**
 * @brief Где на текущем (наклонённом) кадре должна оказаться точка p опорного кадра при движении g.
 *
 * g — движение в «виде строго вниз»: выровнять p, сдвинуть и повернуть на g, вернуть наклон
 * текущего кадра. Без IMU — просто g(p).
 */
static cv::Point2f predict(const Motion &g, cv::Point2f p)
{
    cv::Point2f q = apply(g, lvl_ref(p), ctr);
    return imu_on ? hmap(U_cur, q) : q;
}

/**
 * @brief Подсказка-сдвиг для RVE (он принимает только общий сдвиг): средний сдвиг точек по g.
 * @param g   ожидаемое движение
 * @param div во сколько раз уменьшен кадр (1 — полный, COARSE — копия)
 */
static cv::Point shift_guess(const Motion &g, float div)
{
    if (!imu_on || rp.empty()) return cv::Point(cvRound(g.dx / div), cvRound(g.dy / div));
    cv::Point2f s(0, 0);
    for (size_t i = 0; i < rp.size(); i++) s += predict(g, rp[i].p) - rp[i].p;
    s *= 1.0f / rp.size() / div;
    return cv::Point(cvRound(s.x), cvRound(s.y));
}

/**
 * @brief Положение камеры по движению картинки m «опорный → текущий».
 *
 * Камера движется наоборот картинке: курс Ψ = Ψоп − θ, положение (X, Y) = (X, Y)оп − R(Ψ)·t
 * (R(Ψ) переводит сдвиг из осей кадра в оси первого кадра).
 */
static void pose_from_ref(const Motion &m)
{
    // Курс: по картинке (курс опорного − поворот картинки) или, если включено heading_imu и есть IMU, — по
    // гироскопу / полётному контроллеру: его курс не накапливает ошибку от смены к смене опорного кадра.
    // Смещение по-прежнему меряет камера, а поворачивается оно на этот курс.
    st.psi = tp_.heading_imu && imu_on ? ref_psi + (imu_cur.yaw - imu_ref.yaw) : ref_psi - m.theta;
    double cs = cos(st.psi), sn = sin(st.psi);
    st.X = ref_X - (cs * m.dx - sn * m.dy);
    st.Y = ref_Y - (sn * m.dx + cs * m.dy);
}

/**
 * @brief Сколько миллисекунд прошло с момента t0 (cv::getTickCount()).
 */
static double ms_since(int64 t0)
{
    return (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
}

TrackerParams *tracker_params(void)
{
    return &tp_;
}

void tracker_set_focal(double f)
{
    focal = f;
}

void tracker_use_rve(RveLk *full, RveLk *small)
{
    lk_full = full;
    lk_small = small;
}

int tracker_next_slot(void)
{
    // Опорный кадр лежит в своей ячейке, пока он опорный; новые кадры пишутся в другую.
    return ref_slot >= 0 ? 1 - ref_slot : 0;
}

const TrackerState *tracker_state(void)
{
    return &st;
}

/**
 * @brief Сделать текущий кадр опорным.
 * @param gray кадр
 * @param slot его ячейка RVE или -1 (тогда кадр копируется)
 * @param t    время кадра
 * @param keep точки, которые переходят в новый опорный кадр (их положения на этом кадре)
 */
static void new_ref(const cv::Mat &gray, int slot, double t, const std::vector<RefPoint> &keep)
{
    reference_spot = current_spot;
    ref_slot = slot;
    if (slot >= 0)
        ref = gray;             // ячейку больше не перезаписываем, пока кадр опорный
    else
        gray.copyTo(ref);
    rp.clear();
    for (size_t i = 0; i < keep.size(); i++) {
        RefPoint r = keep[i];
        r.p = r.q;              // положение на этом кадре = положение на новом опорном
        r.miss = 0;
        r.seen = 1;             // переходят только согласные точки
        rp.push_back(r);
    }
    ref_has_imu = imu_cur.valid && focal > 0;   // углы IMU в момент опорного кадра (для выравнивания)
    imu_ref = imu_cur;
    L_ref = L_cur;
    ref_X = st.X;               // путь продолжается с того места, где камера сейчас
    ref_Y = st.Y;
    ref_psi = st.psi;
    m_rc = Motion();            // движение «опорный → текущий» = ничего
    m_meas = Motion();
    t_meas = t;
    ref_n_max = (int)rp.size();             // перешедшие точки — все согласные
    ref_cells_max = 0;
    st.ref_age = 0;
    st.refs++;
    ref_small_ok = 0;           // маленькую копию опорного сделаем, когда понадобится
    ref_small_cpu.release();
    features_reset();           // кадр для поиска точек сменился — «отдых» ячеек больше не верен
}

/**
 * @brief Добавить точки на опорном кадре в ячейках, где их не хватает и которые ещё видны.
 * @param size размер кадра
 * @param b    отступ от края
 * @param all  1 — сразу все ячейки (аварийный поиск), 0 — как обычно, несколько ячеек за кадр
 */
static void fill_ref(cv::Size size, float b, int all = 0)
{
    // Ячейка опорного кадра «видна», если её центр по оценке движения попадает в текущий кадр.
    unsigned char allow[GRID_COLS * GRID_ROWS];
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) {
        cv::Point2f pc((c % GRID_COLS + 0.5f) * size.width / GRID_COLS, (c / GRID_COLS + 0.5f) * size.height / GRID_ROWS);
        cv::Point2f q = predict(m_rc, pc);
        allow[c] = q.x >= b && q.y >= b && q.x < size.width - b && q.y < size.height - b;
    }
    std::vector<cv::Point2f> p(rp.size());
    for (size_t i = 0; i < rp.size(); i++) p[i] = rp[i].p;
    features_fill(ref, p, allow, all);
    for (size_t i = rp.size(); i < p.size(); i++) {
        if (spot_hit(reference_spot, p[i], WIN/2)) continue;
        ++st.added;
        RefPoint r;
        r.id = ++next_pt_id;
        r.p = p[i];
        r.q = predict(m_rc, p[i]);          // где новая точка сейчас — по оценке движения
        r.miss = 0;
        r.found = 0;
        r.inl = 0;
        r.seen = 0;
        r.trail.assign(1, r.q);
        rp.push_back(r);
    }
}

// ---- Поиск новых точек в фоновом потоке ----
// Состояние задания: FJ_NONE — нет, FJ_WORK — поток ищет, FJ_DONE — готово, ждёт, пока заберут.
enum FillJobState { FJ_NONE, FJ_WORK, FJ_DONE, FJ_STOP };
static pthread_t       fill_tid;                                    ///< фоновый поток поиска точек
static int             fill_thread_on = 0;                          ///< 1 — поток запущен
static pthread_mutex_t fill_mtx = PTHREAD_MUTEX_INITIALIZER;        ///< защищает задание ниже
static pthread_cond_t  fill_cv  = PTHREAD_COND_INITIALIZER;         ///< «будильник»: есть задание / готово
static FillJobState    fill_state = FJ_NONE;                        ///< состояние задания
static cv::Mat         fill_img;                ///< опорный кадр задания (ссылка на ту же память)
static std::vector<cv::Point2f> fill_pts;       ///< точки опорного кадра; поток дописывает новые в конец
static size_t          fill_old;                ///< сколько точек было до поиска
static unsigned char   fill_allow[GRID_COLS * GRID_ROWS];   ///< в каких ячейках можно искать
static int             fill_gen;                ///< номер опорного кадра (st.refs), для которого задание
static double          fill_ms;                 ///< сколько поток искал, мс

/**
 * @brief Фоновый поток: ждёт задание, ищет точки (features_fill), сообщает «готово».
 *
 * Пока поток работает, главный поток не трогает ни опорный кадр, ни модуль feature_grid:
 * задание выдаётся в конце кадра, а забирается в следующем кадре до смены опорного.
 */
static void *fill_thread(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&fill_mtx);
    for (;;) {
        while (fill_state != FJ_WORK && fill_state != FJ_STOP)
            pthread_cond_wait(&fill_cv, &fill_mtx);
        if (fill_state == FJ_STOP) break;
        pthread_mutex_unlock(&fill_mtx);
        int64 t0 = cv::getTickCount();
        features_fill(fill_img, fill_pts, fill_allow);      // долгое — без блокировки
        double ms = ms_since(t0);
        pthread_mutex_lock(&fill_mtx);
        fill_ms = ms;
        fill_state = FJ_DONE;
        pthread_cond_broadcast(&fill_cv);
    }
    pthread_mutex_unlock(&fill_mtx);
    return NULL;
}

void tracker_stop_fill(void)
{
    pthread_mutex_lock(&fill_mtx);
    if (!fill_thread_on) {
        pthread_mutex_unlock(&fill_mtx);
        return;
    }
    while (fill_state == FJ_WORK)
        pthread_cond_wait(&fill_cv, &fill_mtx);
    fill_state = FJ_STOP;
    pthread_cond_signal(&fill_cv);
    pthread_mutex_unlock(&fill_mtx);
    pthread_join(fill_tid, NULL);
    // После join только владелец трекера может обращаться к заданию.
    fill_img.release();
    fill_state = FJ_NONE;
    fill_thread_on = 0;
}

/**
 * @brief Отдать фоновому потоку задание: найти точки на опорном кадре (как fill_ref, но не ждать).
 * @param size размер кадра
 * @param b    отступ от края
 * @return 0 — задание отдано, -1 — поток не запустился (тогда надо искать самим)
 */
static int fill_start(cv::Size size, float b)
{
    if (!fill_thread_on) {
        // Резерв для программ, использующих кадры OpenCV до выхода из main.
        static const int exit_status = atexit(tracker_stop_fill);
        if (exit_status != 0 || pthread_create(&fill_tid, NULL, fill_thread, NULL) != 0) return -1;
        fill_thread_on = 1;
    }
    pthread_mutex_lock(&fill_mtx);
    // Ячейки, которые ещё видны в текущем кадре (как в fill_ref).
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) {
        cv::Point2f pc((c % GRID_COLS + 0.5f) * size.width / GRID_COLS, (c / GRID_COLS + 0.5f) * size.height / GRID_ROWS);
        cv::Point2f q = predict(m_rc, pc);
        fill_allow[c] = q.x >= b && q.y >= b && q.x < size.width - b && q.y < size.height - b;
    }
    fill_pts.resize(rp.size());
    for (size_t i = 0; i < rp.size(); i++) fill_pts[i] = rp[i].p;
    fill_old = rp.size();
    fill_img = ref;
    fill_gen = st.refs;
    fill_state = FJ_WORK;
    pthread_cond_broadcast(&fill_cv);
    pthread_mutex_unlock(&fill_mtx);
    return 0;
}

/**
 * @brief Забрать результат фонового поиска (подождать, если поток ещё ищет) и добавить точки.
 *
 * Точки добавляются, только если опорный кадр с тех пор не сменился.
 */
static void fill_finish(void)
{
    pthread_mutex_lock(&fill_mtx);
    if (fill_state == FJ_NONE) { pthread_mutex_unlock(&fill_mtx); return; }
    while (fill_state != FJ_DONE)
        pthread_cond_wait(&fill_cv, &fill_mtx);
    fill_state = FJ_NONE;
    st.ms_fill_bg = fill_ms;
    if (fill_gen == st.refs) {
        for (size_t i = fill_old; i < fill_pts.size(); i++) {
            if (spot_hit(reference_spot, fill_pts[i], WIN/2)) continue;
            ++st.added;
            RefPoint r;
            r.id = ++next_pt_id;
            r.p = fill_pts[i];
            r.q = predict(m_rc, fill_pts[i]);   // где новая точка сейчас — по оценке движения
            r.miss = 0;
            r.found = 0;
            r.inl = 0;
            r.seen = 0;
            r.trail.assign(1, r.q);
            rp.push_back(r);
        }

    }
    fill_img.release();
    pthread_mutex_unlock(&fill_mtx);
}

/**
 * @brief Найти точки опорного кадра в новом (KLT) с подсказкой — оценкой движения.
 * @param gray   новый кадр
 * @param slot   ячейка RVE нового кадра или -1
 * @param center центр кадра (вокруг него поворот в модели движения)
 * @param g      подсказка: ожидаемое движение «опорный → этот кадр»
 * @param[out] q      новые положения точек
 * @param[out] status 1 — найдена, 0 — потеряна
 */
static void klt(const cv::Mat &gray, int slot, cv::Point2f center, const Motion &g,
                std::vector<cv::Point2f> &q, std::vector<unsigned char> &status)
{
    q.clear();
    status.clear();
    if (rp.empty()) return;     // точек нет (ровное место) — искать нечего; OpenCV на пустом списке падает
    std::vector<cv::Point2f> p(rp.size());
    for (size_t i = 0; i < rp.size(); i++) p[i] = rp[i].p;
    if (lk_full && slot >= 0 && ref_slot >= 0) {
        // Аппаратный KLT: оба кадра уже лежат в ячейках RVE, все точки — одним вызовом.
        // RVE принимает подсказку только как общий сдвиг (целые пиксели); поворот KLT доищет сам.
        cv::Point guess = shift_guess(g, 1);
        if (rve_lk_track(lk_full, ref_slot, slot, p, guess, q, status) < 0) {
            q = p;
            status.assign(p.size(), 0);
        }
    } else {
        // OpenCV: подсказка для каждой точки — где она будет по оценке (с поворотом).
        // Флаг OPTFLOW_USE_INITIAL_FLOW — начинать поиск с q.
        q.resize(p.size());
        // shift_only_guess — как у RVE: всем точкам один общий сдвиг (чтобы повторить поведение платы).
        cv::Point sg = shift_guess(g, 1);
        for (size_t i = 0; i < p.size(); i++)
            q[i] = tp_.shift_only_guess ? p[i] + cv::Point2f((float)sg.x, (float)sg.y) : predict(g, p[i]);
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(ref, gray, p, q, status, err, cv::Size(WIN, WIN), LEVELS,
                                 cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01),
                                 cv::OPTFLOW_USE_INITIAL_FLOW);
    }
}

/**
 * @brief Пиксель полного кадра → пиксель копии ×1/COARSE (пиксель копии — блок COARSE×COARSE).
 */
static cv::Point2f to_small(cv::Point2f p)
{
    const float h = (COARSE - 1) / 2.0f;
    return cv::Point2f((p.x - h) / COARSE, (p.y - h) / COARSE);
}

/**
 * @brief Пиксель копии ×1/COARSE → пиксель полного кадра.
 */
static cv::Point2f from_small(cv::Point2f p)
{
    const float h = (COARSE - 1) / 2.0f;
    return cv::Point2f(p.x * COARSE + h, p.y * COARSE + h);
}

/**
 * @brief Грубая оценка движения «опорный → этот кадр» по маленьким копиям кадров.
 *
 * Точки опорного кадра ищутся KLT на копиях ×1/COARSE (там большие сдвиги маленькие), по ним
 * RANSAC с порогом пошире. Результат — подсказка для точного KLT на полном кадре.
 * @param gray   новый кадр (полный)
 * @param slot   его ячейка RVE или -1
 * @param center центр кадра
 * @param g      подсказка для грубого поиска (что известно о движении)
 * @param[out] out грубое движение (пиксели полного кадра)
 * @return 0 — получилось (достаточно согласных точек), -1 — нет
 */
static int coarse_motion(const cv::Mat &gray, int slot, cv::Point2f center, const Motion &g, Motion &out)
{
    if (rp.empty()) return -1;  // точек нет — оценивать не по чему
    int sw = gray.cols / COARSE, sh = gray.rows / COARSE;
    float k = gray.cols / (float)BASE_W;
    std::vector<cv::Point2f> ps(rp.size()), qs;
    std::vector<unsigned char> status;
    for (size_t i = 0; i < rp.size(); i++) ps[i] = to_small(rp[i].p);
    if (lk_full && lk_small && slot >= 0 && ref_slot >= 0) {
        // RGA уменьшает кадры прямо из ячеек полного кадра в ячейки копий: опорный — один раз
        // на опорный кадр (ячейка 0), текущий — каждый раз (ячейка 1). Процессор не участвует.
        if (!ref_small_ok) {
            if (rga_scale_gray(rve_lk_slot_fd(lk_full, ref_slot), gray.cols, gray.rows,
                               rve_lk_slot_fd(lk_small, 0), sw, sh) < 0) return -1;
            ref_small_ok = 1;
        }
        if (rga_scale_gray(rve_lk_slot_fd(lk_full, slot), gray.cols, gray.rows,
                           rve_lk_slot_fd(lk_small, 1), sw, sh) < 0) return -1;
        cv::Point guess = shift_guess(g, COARSE);
        if (rve_lk_track(lk_small, 0, 1, ps, guess, qs, status) < 0) return -1;
    } else {
        // -cpu: копии делает процессор, KLT — OpenCV (с подсказкой для каждой точки).
        cv::Mat cur_small;
        if (ref_small_cpu.empty()) cv::resize(ref, ref_small_cpu, cv::Size(sw, sh), 0, 0, cv::INTER_AREA);
        cv::resize(gray, cur_small, cv::Size(sw, sh), 0, 0, cv::INTER_AREA);
        qs.resize(ps.size());
        cv::Point sg = shift_guess(g, COARSE);
        for (size_t i = 0; i < ps.size(); i++)
            qs[i] = tp_.shift_only_guess ? ps[i] + cv::Point2f((float)sg.x, (float)sg.y) : to_small(predict(g, rp[i].p));
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(ref_small_cpu, cur_small, ps, qs, status, err, cv::Size(WIN, WIN), LEVELS,
                                 cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01),
                                 cv::OPTFLOW_USE_INITIAL_FLOW);
    }
    // Пары «опорный → текущий» в пикселях полного кадра (выровненные, если есть IMU);
    // RANSAC с порогом в 1 пиксель копии.
    std::vector<cv::Point2f> p1, q1, q1raw;
    float b = 2.0f;                                 // отступ от края копии, пикселей копии
    for (size_t i = 0; i < qs.size(); i++) {
        if (!status[i] || qs[i].x < b || qs[i].y < b || qs[i].x >= sw - b || qs[i].y >= sh - b) continue;
        cv::Point2f qf = from_small(qs[i]);
        if (spot_hit(reference_spot, rp[i].p, COARSE*WIN/2) ||
            spot_hit(current_spot, qf, COARSE*WIN/2)) continue;
        p1.push_back(lvl_ref(rp[i].p));
        q1.push_back(lvl_cur(qf));
        q1raw.push_back(qf);
    }
    std::vector<unsigned char> inl;
    if (motion_ransac(p1, q1, center, RANSAC_THR * k * 3, out, inl) != 0) return -1;
    int used[GRID_COLS * GRID_ROWS] = { 0 }, cells = 0;
    for (size_t i = 0; i < q1raw.size(); i++)
        if (inl[i]) used[features_cell(q1raw[i], gray.size())] = 1;
    for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) cells += used[c];
    return out.inliers >= MIN_INLIERS && cells >= MIN_CELLS ? 0 : -1;
}

/**
 * @brief Обновить скорость картинки по двум измерениям подряд (OK-кадрам).
 *
 * Движение между измерениями = m_meas⁻¹, потом m_rc (оба — от одного опорного кадра);
 * делим на время между ними. Сглаживание — чтобы дрожь не стала «скоростью».
 */
static void update_velocity(double t)
{
    double dtm = t - t_meas;
    if (t_meas > 0 && dtm > 0 && dtm < DT_MAX) {
        Motion d = compose(inverse(m_meas), m_rc);
        double vx = d.dx / dtm, vy = d.dy / dtm, vth = d.theta / dtm;
        if (have_v) {
            st.vx  = V_SMOOTH * st.vx  + (1 - V_SMOOTH) * vx;
            st.vy  = V_SMOOTH * st.vy  + (1 - V_SMOOTH) * vy;
            st.vth = V_SMOOTH * st.vth + (1 - V_SMOOTH) * vth;
        } else {
            st.vx = vx; st.vy = vy; st.vth = vth;
            have_v = 1;
        }
    }
    m_meas = m_rc;
    t_meas = t;
}

/**
 * @brief Забыть скорость (после потери ей больше не верим).
 */
static void forget_velocity(void)
{
    have_v = 0;
    v_trusted = 0;
    ok_run = 0;
    st.vx = st.vy = st.vth = 0;
}

// ---- Автоподстройка порогов поиска точек ----
static float at_feig0 = 0;      ///< заданный feig (из настроек) — «потолок» и точка возврата
static int   at_fdw0 = 0;       ///< заданный detect_w — «пол» (самый дешёвый)
static int   at_frames = 0;     ///< кадров с прошлого решения
static int   at_inl_sum = 0;    ///< сумма согласных точек за эти кадры (по OK-кадрам)
static int   at_ok = 0;         ///< OK-кадров за эти кадры
static int   at_added = 0;      ///< новых точек добавлено за эти кадры
static int   at_unseen = 0;     ///< новых точек выбыло, так и не прижившись

/**
 * @brief Автоподстройка feig и detect_w по числу согласных точек (раз в AT_EVERY кадров).
 *
 * Цель — держать согласных точек между AT_LOW и AT_HIGH:
 *  - мало → искать «смелее»: сначала ниже feig (слабые углы), упёрлись — больше detect_w (мелкие детали);
 *    совсем мало (меньше AT_LOW/2 или надёжных кадров нет вовсе) — шаг feig крупнее (×0,5);
 *  - много → вернуться к дешёвому: сначала меньше detect_w (поиск быстрее), потом feig обратно вверх;
 *  - если больше половины новых точек выбывает, ни разу не найдясь, — порог опустился в шум
 *    (или ниже того, что берёт RVE): feig вверх, что бы ни говорил счёт точек.
 * Заданные в настройках значения — стартовая точка: feig от неё вниз (до /AT_FEIG_DIV), detect_w вверх
 * (до ×AT_FDW_MUL). detect_w меняется ступенями «копия меньше кадра в целое число раз» (320, 384, 480, 640…).
 * Вызывать, только когда фоновый поиск не идёт (он читает эти настройки).
 * @param w ширина кадра
 */
static void auto_tune(int w)
{
    FeatureParams *fp = features_params();
    if (at_feig0 == 0) { at_feig0 = fp->min_eig; at_fdw0 = fp->detect_w; }
    if (!tp_.auto_tune || ++at_frames < AT_EVERY) return;
    int f = (int)(w / (float)fp->detect_w + 0.5f), f0 = (int)(w / (float)at_fdw0 + 0.5f);
    int f_min = std::max(1, (int)(w / (float)(at_fdw0 * AT_FDW_MUL) + 0.5f));
    float inl = at_ok ? at_inl_sum / (float)at_ok : 0;
    const char *what = NULL;
    if (at_added >= 8 && at_unseen > AT_UNSEEN * at_added && fp->min_eig < at_feig0) {
        fp->min_eig = std::min(at_feig0, fp->min_eig / AT_FEIG_STEP);
        what = "feig+ (noise)";
    } else if (inl < AT_LOW) {
        // Совсем плохо (нет надёжных кадров или точек меньше половины нормы) — шаг крупнее.
        float step = inl < AT_LOW / 2 ? AT_FEIG_STEP * AT_FEIG_STEP * AT_FEIG_STEP : AT_FEIG_STEP;
        if (fp->min_eig > at_feig0 / AT_FEIG_DIV * 1.001f) {
            fp->min_eig = std::max(at_feig0 / AT_FEIG_DIV, fp->min_eig * step);
            what = "feig-";
        } else if (f > f_min) {
            fp->detect_w = w / (f - 1);
            what = "fdw+";
        }
    } else if (inl > AT_HIGH) {
        if (f < f0) {
            fp->detect_w = w / (f + 1);
            what = "fdw-";
        } else if (fp->min_eig < at_feig0 * 0.999f) {
            fp->min_eig = std::min(at_feig0, fp->min_eig / AT_FEIG_STEP);
            what = "feig+";
        }
    }
    if (what) st.tune = what;
    at_frames = at_inl_sum = at_ok = at_added = at_unseen = 0;
}

static int at_emerg_wait = 0;    ///< кадров до следующей возможной аварийной подстройки

/**
 * @brief Аварийная автоподстройка: на опорном кадре точек меньше AT_EMERG — сразу искать «до упора».
 *
 * Обычная автоподстройка двигает feig на 20 % раз в AT_EVERY кадров: от заданного до нижнего предела —
 * десятки кадров. На старте над водой или песком это полсекунды-секунда без точек (LOST), а после
 * BAD_MAX плохих кадров опорный сбрасывается и путь за это время теряется. Здесь — в том же кадре:
 * feig сразу до нижнего предела, и поиск заново по всем ячейкам (отдых ячеек сброшен); точек всё ещё
 * мало — detect_w до верхнего предела и ещё раз. Потом обычная автоподстройка вернёт пороги назад,
 * когда точек станет много. Вызывать, только когда фоновый поиск не идёт.
 * @param size размер кадра
 * @param b    отступ от края
 */
static void emergency_fill(cv::Size size, float b)
{
    if (at_emerg_wait > 0) at_emerg_wait--;
    if (!tp_.auto_tune || (int)rp.size() >= AT_EMERG || at_emerg_wait > 0) return;
    FeatureParams *fp = features_params();
    if (at_feig0 == 0) { at_feig0 = fp->min_eig; at_fdw0 = fp->detect_w; }
    float feig_min = at_feig0 / AT_FEIG_DIV;
    int f_min = std::max(1, (int)(size.width / (float)(at_fdw0 * AT_FDW_MUL) + 0.5f));
    int fdw_max = size.width / f_min;
    if (fp->min_eig <= feig_min * 1.001f && fp->detect_w >= fdw_max) return;     // и так «до упора»
    at_emerg_wait = AT_EMERG_EVERY;
    if (fp->min_eig > feig_min * 1.001f) {
        fp->min_eig = feig_min;
        features_reset();                   // ячейки, где углов «не было», проверить снова — порог другой
        fill_ref(size, b, 1);
    }
    if ((int)rp.size() < AT_EMERG && fp->detect_w < fdw_max) {
        fp->detect_w = fdw_max;             // мелкие детали: копия для поиска крупнее
        features_reset();
        fill_ref(size, b, 1);
    }
    st.tune = "emergency";
    at_frames = at_inl_sum = at_ok = at_added = at_unseen = 0;     // обычная подстройка — с чистого счёта
}

static MaskedPhaseState phase_state; ///< Предыдущая малая копия; полного дополнительного кадра нет.
static const int PHASE_ANCHORS = 10; ///< Ёмкость кольца принятых опор.
static const double PHASE_RECOVERY_SECONDS = .2; ///< Предел возраста опоры, с.
static const double PHASE_HINT_SECONDS = .15; ///< Срок доверия скорости после принятого измерения.
/** @brief Опора с известной накопленной позицией в общих пиксельных осях. */
struct PhaseAnchor {
    MaskedPhaseState state; ///< Малая копия и ориентация, независимо от соседней пары.
    double time = -1;       ///< Время опоры; -1 — пустая запись.
    double x = 0, y = 0;    ///< Принятая позиция на момент опоры.
    double quality = 0;    ///< Отклик принятого измерения.
    int frame = 0;         ///< Номер кадра внутри текущей фазовой серии.
};
static PhaseAnchor phase_anchors[PHASE_ANCHORS]; ///< Кольцо последних принятых кадров.
static int phase_anchor_write = 0, phase_frame = 0; ///< Индекс записи и счётчик кадров.
static cv::Point2d phase_rate; ///< Скорость камеры в общих пиксельных осях, только по измерениям.
static double phase_rate_time = -1; ///< Время последнего принятого измерения скорости.
static int phase_rate_samples = 0; ///< Для прогноза требуются минимум две принятые оценки.

/** @brief Сбросить кольцо и прогноз, не меняя накопленную позицию. */
static void phase_history_clear(void)
{
    for (int i=0;i<PHASE_ANCHORS;i++) phase_anchors[i]=PhaseAnchor();
    phase_anchor_write=phase_frame=phase_rate_samples=0;
    phase_rate=cv::Point2d(); phase_rate_time=-1;
}

/** @brief Перевести прогноз движения камеры в сдвиг текстуры опорного кадра.
 * @param movement движение в общих осях @param yaw курс опоры @return сдвиг текстуры. */
static cv::Point2d phase_texture_hint(cv::Point2d movement,double yaw)
{
    double c=cos(yaw), s=sin(yaw);
    return cv::Point2d(-c*movement.x-s*movement.y,s*movement.x-c*movement.y);
}

static int selected_algorithm = -1;  ///< -1 — первый кадр или сброс.
static int height_low = -1;          ///< Запомненный диапазон высоты; гистерезис ±1 м.
static TiltFilter tilt_filter;      ///< Крен и тангаж в момент последних обработанных кадров.
static double dispatch_time = -1;    ///< Метка предыдущего кадра, для обнаружения разрывов.
static cv::Size dispatch_size;       ///< Размер предыдущего кадра.
static double phase_yaw_offset = 0;  ///< Привязка IMU к общему курсу при включении фазы.

int tracker_option(const char *key, const char *value)
{
    while (*key == '-') key++;
    if (!strcmp(key, "vo-mode")) {
        if (!strcmp(value,"klt")) tp_.algorithm=VO_KLT;
        else if (!strcmp(value,"phase")) tp_.algorithm=VO_PHASE;
        else if (!strcmp(value,"height")) tp_.algorithm=VO_HEIGHT;
        else return -1;
        return 1;
    }
    if (strcmp(key,"vo-height") && strcmp(key,"phase-width") && strcmp(key,"phase-response") &&
        strcmp(key,"phase-overlap") && strcmp(key,"phase-crop") && strcmp(key,"phase-psr") &&
        strcmp(key,"tilt-filter-ms") && strcmp(key,"phase-response-auto")) return 0;
    char *end = NULL;
    double v = strtod(value,&end);
    if (!*value || *end || !std::isfinite(v)) return -1;
    if (!strcmp(key,"vo-height")) { if (v<=0) return -1; tp_.height_threshold=v; }
    else if (!strcmp(key,"phase-width")) { if (v<32 || v>512 || v!=floor(v)) return -1; tp_.phase_width=v; }
    else if (!strcmp(key,"tilt-filter-ms")) {
        if (v<0 || v>std::numeric_limits<float>::max()) return -1;
        tp_.tilt_filter_ms=static_cast<float>(v);
    }
    else if (!strcmp(key,"phase-response-auto")) {
        if (v<0 || v>std::numeric_limits<float>::max()) return -1;
        tp_.phase_response_auto=static_cast<float>(v);
    }
    else if (!strcmp(key,"phase-psr")) { if (v<0) return -1; tp_.phase_psr=v; }
    else {
        if (v<0 || v>1) return -1;
        if (!strcmp(key,"phase-response")) tp_.phase_response=v;
        if (!strcmp(key,"phase-overlap")) tp_.phase_overlap=v;
        if (!strcmp(key,"phase-crop")) tp_.phase_crop=v;
    }
    return 1;
}

/** @brief Освободить опорные данные после завершения фоновых задач, сохранив общий путь. */
static void discard_reference(void)
{
    fill_finish();
    cond_finish();
    ref.release(); ref_small_cpu.release(); ref_slot=-1; ref_small_ok=0;
    rp.clear(); features_reset();
    ref_n_max=ref_cells_max=0;
    have_v=ok_run=v_trusted=dr_on=dr_run=bad_run=0;
    dr_vx=dr_vy=dr_vth=0;
    m_rc=Motion(); m_meas=Motion(); t_meas=-1; t_prev=-1;
    imu_on=ref_has_imu=0;
    tilt_filter = TiltFilter{};
    at_frames=at_inl_sum=at_ok=at_added=at_unseen=0;
    st.vx=st.vy=st.vth=0;
    st.m=Motion(); st.guess=Motion();
    st.points=st.tracked=st.cells=st.added=st.pred_run=st.coarse=st.ok=0;
    st.ms_coarse=st.ms_klt=st.ms_ransac=st.ms_fill=st.ms_fill_bg=0;
    st.mode=TM_LOST; st.phase=PhaseInfo();
    masked_phase_init(phase_state,tp_.phase_width,tp_.phase_response,
                      tp_.phase_overlap,tp_.phase_crop,tp_.required_phase_psr());
    phase_history_clear();
}

void tracker_reset(void)
{
    discard_reference();
    st=TrackerState(); st.mode=TM_LOST; st.noise=-1;
    at_feig0=0; at_fdw0=at_emerg_wait=0;
    selected_algorithm=height_low=-1; dispatch_time=-1; dispatch_size=cv::Size();
    next_pt_id=0;
}

/** @brief Обработать кадр прежним KLT: общий диспетчер вызывает только выбранный метод. */
static void tracker_update_klt(const cv::Mat &gray, int slot, double t, const ImuSample *imu)
{
    float k = gray.cols / (float)BASE_W;            // 1 для 320×180, 6 для 1920×1080
    // Время от прошлого кадра — по меткам камеры (fps плавает, кадры могут пропадать).
    st.dt = t_prev >= 0 ? t - t_prev : DT_DEFAULT;
    t_prev = t;
    cv::Point2f center(gray.cols / 2.0f, gray.rows / 2.0f);
    float b = BORDER * k;
    ctr = center;

    // Углы IMU на этом кадре: выравнивание текущего кадра (и обратное — для подсказки KLT).
    imu_cur = imu ? *imu : ImuSample();
    if (imu_cur.valid && focal > 0) {
        L_cur = tilt_homography(imu_cur.roll, imu_cur.pitch);
        U_cur = L_cur.inv();
    }
    imu_on = imu_cur.valid && focal > 0 && ref_has_imu;
    st.imu = imu_on;

    if (!st.tune) st.tune = "-";
    st.noise = cond_state()->noise;                 // -1, пока анализатор ещё ничего не измерил
    st.points = (int)rp.size();
    st.tracked = 0;
    st.ok = 0;
    st.cells = 0;
    st.added = 0;
    st.m = Motion();
    st.ms_klt = st.ms_ransac = st.ms_fill = st.ms_fill_bg = 0;

    // Первый кадр — сразу опорный, точки по всей сетке.
    if (ref.empty()) {
        new_ref(gray, slot, t, std::vector<RefPoint>());
        int64 t1 = cv::getTickCount();
        fill_ref(gray.size(), b);
        emergency_fill(gray.size(), b);     // бедная сцена с первого кадра — пороги сразу вниз
        st.ms_fill = ms_since(t1);
        st.points = (int)rp.size();
        return;
    }
    st.ref_age++;

    // ---- 1. KLT от опорного кадра с подсказкой ----
    // Подсказка: движение до прошлого кадра + (если скорости верим) скорость × время кадра.
    Motion g = m_rc;
    if (v_trusted && st.dt > 0 && st.dt < DT_MAX) {
        Motion step = {};
        step.dx = (float)(st.vx * st.dt);
        step.dy = (float)(st.vy * st.dt);
        step.theta = (float)(st.vth * st.dt);
        g = compose(m_rc, step);
    }
    // Идёт счисление (потеря) — точки ищем там, куда их унесла бы скорость до потери.
    if (dr_on && dr_run < DR_MAX && st.dt > 0 && st.dt < DT_MAX) {
        Motion step = {};
        step.dx = (float)(dr_vx * st.dt);
        step.dy = (float)(dr_vy * st.dt);
        step.theta = (float)(dr_vth * st.dt);
        g = compose(m_rc, step);
    }
    // С гироскопом поворот известен точнее, чем по скорости: курс от опорного кадра — по IMU
    // (картинка поворачивается наоборот камере: θ = −Δкурса).
    if (imu_on) g.theta = (float)-(imu_cur.yaw - imu_ref.yaw);
    // Хорошей подсказки нет (прошлый кадр не OK или скорости не верим) — сначала грубая оценка
    // по маленьким копиям; получилась — она и есть подсказка.
    st.coarse = 0;
    st.ms_coarse = 0;
    if ((st.mode != TM_OK || !v_trusted) && gray.cols >= 960) {
        int64 tc = cv::getTickCount();
        Motion mc;
        if (coarse_motion(gray, slot, center, g, mc) == 0) {
            g = mc;
            st.coarse = 1;
        } else {
            st.coarse = 2;
        }
        st.ms_coarse = ms_since(tc);
    }
    st.guess = g;
    std::vector<cv::Point2f> q;
    std::vector<unsigned char> status;
    // Анализатор условий считает в своём потоке, пока этот ждёт RVE (кадр до cond_finish не меняется).
    cond_start(gray);
    int64 t0 = cv::getTickCount();
    klt(gray, slot, center, g, q, status);
    st.ms_klt = ms_since(t0);

    // Найденные и не у края (у края окно KLT вылезает за кадр) — пары «опорный → текущий».
    // С IMU пары выравниваются («вид строго вниз»): q1raw — где точка на самом кадре.
    std::vector<cv::Point2f> p1, q1, q1raw;
    std::vector<int> idx1;                          // номер точки в rp для каждой пары
    for (size_t i = 0; i < rp.size(); i++) {
        rp[i].inl = 0;
        rp[i].found = 0;
        if (!status[i] || spot_hit(reference_spot, rp[i].p, WIN/2) ||
            spot_hit(current_spot, q[i], WIN/2)) continue;
        if (q[i].x < b || q[i].y < b || q[i].x >= gray.cols - b || q[i].y >= gray.rows - b) continue;
        p1.push_back(lvl_ref(rp[i].p));
        q1.push_back(lvl_cur(q[i]));
        q1raw.push_back(q[i]);
        idx1.push_back((int)i);
    }
    st.tracked = (int)p1.size();

    // ---- 2. RANSAC: движение «опорный → текущий», выбросы долой ----
    std::vector<unsigned char> inl;
    t0 = cv::getTickCount();
    if (motion_ransac(p1, q1, center, RANSAC_THR * k, st.m, inl) == 0) {
        // Сколько ячеек сетки покрыто согласными точками: если все они в одном углу,
        // поворот определён плохо и одна помеха может всё испортить.
        int used[GRID_COLS * GRID_ROWS] = { 0 };
        for (size_t i = 0; i < q1raw.size(); i++)
            if (inl[i]) used[features_cell(q1raw[i], gray.size())] = 1;
        for (int c = 0; c < GRID_COLS * GRID_ROWS; c++) st.cells += used[c];
        st.ok = st.m.inliers >= MIN_INLIERS && st.cells >= MIN_CELLS;
    } else {
        inl.assign(p1.size(), 0);
    }
    st.ms_ransac = ms_since(t0);

    // ---- 3. Путь и скорость ----
    if (st.ok) {
        // Измерено: путь = опорный + измеренное движение (не прибавка к прошлому кадру!).
        m_rc = st.m;
        pose_from_ref(m_rc);
        update_velocity(t);
        st.mode = TM_OK;
        bad_run = 0;
        dr_on = 0;                  // измерили — счисление больше не нужно
        // Запас прогноза восстанавливается только после серии надёжных кадров.
        if (++ok_run >= OK_RUN_MIN) {
            v_trusted = 1;
            st.pred_run = 0;
        }
        st.frames_ok++;
    } else {
        bad_run++;
        ok_run = 0;
        if (st.coarse == 1) {
            // Точный KLT не справился, но грубая оценка по маленьким копиям получилась — это всё же
            // измерение (точность ~пиксель копии), лучше прогноза: путь по ней. Запас прогноза не тратим.
            m_rc = g;
            pose_from_ref(m_rc);
            st.mode = TM_PRED;
            st.frames_pred++;
        } else if (v_trusted && st.pred_run < PRED_MAX && st.dt > 0 && st.dt < DT_MAX) {
            // Не измерено: путь по прогнозу «та же скорость». Опорный кадр не трогаем —
            // следующий хороший кадр даст всё движение от опорного сразу.
            m_rc = g;
            pose_from_ref(m_rc);
            st.mode = TM_PRED;
            st.pred_run++;
            st.frames_pred++;
        } else {
            // Измерить нечем и прогноз исчерпан. Скорость до потери запоминаем для счисления
            // (если ей верили), сама скорость забывается. Опорный пока держим — вдруг смаз пройдёт
            // и точки найдутся снова (тогда путь сразу встанет на измеренное место).
            st.mode = TM_LOST;
            if (v_trusted && !dr_on) {
                dr_on = 1;
                dr_run = 0;
                dr_vx = st.vx; dr_vy = st.vy; dr_vth = st.vth;
            }
            forget_velocity();
            st.frames_lost++;
            if (dr_on && dr_run < DR_MAX && st.dt > 0 && st.dt < DT_MAX) {
                // Счисление: самолёт не останавливается — путь идёт по скорости до потери (курс — по
                // гироскопу, если есть). Не дольше DR_MAX кадров: дальше скорость уже не та, путь стоит.
                m_rc = g;
                if (imu_on) m_rc.theta = (float)-(imu_cur.yaw - imu_ref.yaw);
                pose_from_ref(m_rc);
                dr_run++;
            } else if (imu_on) {
                // С гироскопом курс не «застывает»: самолёт продолжает разворот, и это известно.
                st.psi = ref_psi + (imu_cur.yaw - imu_ref.yaw);
            }
        }
    }

    // ---- 4. Точки: положения, промахи, хвосты ----
    // Сначала все — по оценке движения, потом найденные — на найденное место.
    for (size_t i = 0; i < rp.size(); i++) rp[i].q = predict(m_rc, rp[i].p);
    std::vector<unsigned char> hit(rp.size(), 0);
    for (size_t j = 0; j < idx1.size(); j++) {
        RefPoint &r = rp[idx1[j]];
        r.q = q1raw[j];
        r.found = 1;
        r.inl = inl[j];
        hit[idx1[j]] = st.ok && inl[j];
    }
    // В хвост — только проверенные положения (найдена и согласна на надёжном кадре): иначе хвосты
    // рисуют мусор (ложное «нашлась» или место по устаревшей оценке) и мешают понять, что происходит.
    for (size_t i = 0; i < rp.size(); i++) {
        if (!hit[i]) continue;
        rp[i].trail.push_back(rp[i].q);
        if ((int)rp[i].trail.size() > TRAIL_LEN) rp[i].trail.erase(rp[i].trail.begin());
    }
    std::vector<int> rest_cells;                    // ячейки, где новые точки «не прижились»
    if (st.ok) {
        // Промахи считаем только на надёжных кадрах (на плохом кадре виноват кадр, а не точка).
        // Точку выбрасываем только после MISS_MAX промахов подряд — «второй шанс».
        std::vector<RefPoint> alive;
        for (size_t i = 0; i < rp.size(); i++) {
            rp[i].miss = hit[i] ? 0 : rp[i].miss + 1;
            if (hit[i]) rp[i].seen = 1;
            if (rp[i].miss < MISS_MAX) alive.push_back(rp[i]);
            // Новая точка так ни разу и не нашлась (RVE не берёт слишком слабые) — её ячейке «отдых»,
            // иначе поиск будет ставить туда ту же точку каждый кадр.
            else if (!rp[i].seen) rest_cells.push_back(features_cell(rp[i].p, gray.size()));
        }
        rp.swap(alive);
    }

    // Точки, которые фоновый поток нашёл за время KLT (задание отдано в конце прошлого кадра).
    int64 tw = cv::getTickCount();
    fill_finish();
    cond_finish();                                  // оценка условий — всегда здесь (повторяемость)
    st.noise = cond_state()->noise;
    st.ms_fill = ms_since(tw);
    for (size_t i = 0; i < rest_cells.size(); i++)     // фоновый поиск закончен — feature_grid снова наш
        features_rest(rest_cells[i]);
    // Автоподстройка порогов поиска: копим статистику, раз в AT_EVERY кадров решаем (поиск сейчас не идёт).
    if (st.ok) { at_inl_sum += st.m.inliers; at_ok++; }
    at_added += st.added;
    at_unseen += (int)rest_cells.size();
    auto_tune(gray.cols);
    st.feig = features_params()->min_eig;
    st.fdw = features_params()->detect_w;

    // ---- 5. Смена опорного кадра ----
    if (st.ok) {
        if (st.cells > ref_cells_max) ref_cells_max = st.cells;
        if (st.m.inliers > ref_n_max) ref_n_max = st.m.inliers;
        float rot = fabsf(st.m.theta) * 180 / (float)M_PI;
        float shift = sqrtf(st.m.dx * st.m.dx + st.m.dy * st.m.dy);
        const char *why = NULL;
        // Точек мало: меньше половины от того, что было, или меньше min_keep — но во втором случае
        // только если у опорного их было заметно больше (на бедной сцене больше и не будет,
        // и менять опорный каждый кадр бессмысленно — каждая смена добавляет ошибку).
        if (st.m.inliers < ref_n_max / 2 || (st.m.inliers < tp_.min_keep && st.m.inliers * 4 < ref_n_max * 3))
            why = "points";
        else if (st.cells < ref_cells_max / 2) why = "cells";
        else if (shift > gray.cols * tp_.shift_frac) why = "shift";
        else if (rot > tp_.rot_max_deg) why = "rot";
        if (why) {
            // Согласные точки переходят в новый опорный кадр (их место на этом кадре точно известно).
            std::vector<RefPoint> keep;
            for (size_t i = 0; i < rp.size(); i++)
                if (rp[i].inl && rp[i].miss == 0) keep.push_back(rp[i]);
            new_ref(gray, slot, t, keep);
            st.ref_why = why;
        }
    } else if (bad_run >= BAD_MAX) {
        // Слишком долго не удаётся сравнить с опорным — начинаем заново с этого кадра. Путь новый
        // опорный начинает с текущего места: при счислении — с места по скорости (движение за потерю
        // сохраняется приближённо), без него — с места, где путь стоял.
        new_ref(gray, slot, t, std::vector<RefPoint>());
        st.ref_why = "lost";
        bad_run = 0;
    }

    // ---- 6. Пополнение: точки ставятся на опорном кадре, в видимых ячейках ----
    // Обычно — в фоне (заберём в следующем кадре, после KLT). Сразу — если опорный кадр новый или
    // точек мало (меньше min_keep): тогда каждая точка нужна уже на следующем кадре.
    if (tp_.fill_async && st.ref_age > 0 && (int)rp.size() >= tp_.min_keep && fill_start(gray.size(), b) == 0)
        return;
    int64 t1 = cv::getTickCount();
    fill_ref(gray.size(), b);
    emergency_fill(gray.size(), b);         // точек всё равно почти нет — пороги сразу вниз, искать снова
    st.ms_fill += ms_since(t1);
}

void tracker_update(const cv::Mat &gray, int slot, double t, const ImuSample *imu, double height, cv::Rect spot)
{
    st.phase_min_response=NAN;
    current_spot = spot;
    const bool valid_height=std::isfinite(height) && height>0;
    const bool valid_imu=imu && imu->valid && focal>0 && std::isfinite(imu->roll) &&
                         std::isfinite(imu->pitch) && std::isfinite(imu->yaw);
    imu=valid_imu ? imu : NULL;
    st.no_height=tp_.algorithm==VO_HEIGHT && !valid_height;
    int method=tp_.algorithm;
    if (method==VO_HEIGHT) {
        if (valid_height) {
            if (height_low<0) height_low=height<tp_.height_threshold+1.0;
            else if (height<tp_.height_threshold-1.0) height_low=1;
            else if (height>=tp_.height_threshold+1.0) height_low=0;
        }
        method=height_low==1 ? tp_.low_algorithm : tp_.high_algorithm;
    }
    double dt=dispatch_time>=0 ? t-dispatch_time : 0;
    bool restart=selected_algorithm!=method || dispatch_size!=gray.size() || dt<=0 || dt>DT_MAX;
    // При пропаже высоты сохраняем диапазон, но не измеряем мост через неизвестный участок.
    if (st.no_height || !std::isfinite(t)) {
        discard_reference(); selected_algorithm=-1;
        st.algorithm=method; st.initialized=0; st.imu=0;
        st.frames_lost++; dispatch_time=-1;
        return;
    }
    if (restart) discard_reference();
    const ImuSample filtered = tilt_filter.update(imu ? *imu : ImuSample{}, t, tp_.tilt_filter_ms);
    imu = filtered.valid ? &filtered : NULL;
    selected_algorithm=method; dispatch_time=t; dispatch_size=gray.size();
    st.algorithm=method; st.initialized=restart;
    if (method==VO_KLT) {
        tracker_update_klt(gray,slot,t,imu);
        return;
    }
    // Фаза не запускает KLT, поиск точек или анализатор шума.
    bool imu_changed=phase_state.ready && phase_state.previous_imu!=(int)valid_imu;
    if ((!phase_state.ready || imu_changed) && valid_imu) phase_yaw_offset=st.psi-imu->yaw;
    double yaw=valid_imu ? imu->yaw+phase_yaw_offset : st.psi;
    if (imu_changed) phase_history_clear();
    phase_frame++;
    bool hint_valid=phase_rate_samples>=2 && phase_rate_time>=0 &&
                    t-phase_rate_time<=PHASE_HINT_SECONDS && dt>0;
    cv::Point2d hint=hint_valid ? phase_texture_hint(phase_rate*dt,phase_state.yaw) : cv::Point2d();
    // При прогнозе за пределами заметного перекрытия используем обычную пару.
    if (fabs(hint.x)>.4*gray.cols || fabs(hint.y)>.4*gray.rows) hint=cv::Point2d();
    bool had_gap=phase_rate_time>=0 && t-phase_rate_time>dt+1e-6;
    MaskedPhaseResult result;
    double ms=masked_phase_update(phase_state,gray,focal,valid_imu,
                                  valid_imu?imu->roll:0,valid_imu?imu->pitch:0,yaw,result,0,hint,spot,true);
    if (valid_imu) {
        phase_yaw_offset+=phase_state.yaw-yaw;
        yaw=phase_state.yaw;
    }
    int recovered=0, span=1;
    double measured_dt=dt, origin_x=st.X, origin_y=st.Y;
    if (result.ready && (!result.accepted || had_gap)) {
        int best=-1;
        double best_score=-1;
        cv::Point2d best_hint;
        // Дешёвый выбор опоры без FFT: возраст, качество и ожидаемое перекрытие.
        for (int i=0;i<PHASE_ANCHORS;i++) {
            const PhaseAnchor &a=phase_anchors[i];
            double age=t-a.time;
            if (a.time<0 || age<=0 || age>PHASE_RECOVERY_SECONDS+1e-9 ||
                a.state.previous_imu!=(int)valid_imu) continue;
            bool same_pair=phase_frame-a.frame==1;
            // Можно повторить соседнюю пару без неудачной подсказки, но не дважды одинаковую.
            if (same_pair && (result.accepted || (hint.x==0 && hint.y==0))) continue;
            cv::Point2d guess;
            if (hint_valid && !same_pair) {
                cv::Point2d target(st.X,st.Y);
                target+=phase_rate*(t-phase_rate_time);
                guess=phase_texture_hint(target-cv::Point2d(a.x,a.y),a.state.yaw);
            }
            double overlap=std::max(0.,1-fabs(guess.x)/gray.cols)*std::max(0.,1-fabs(guess.y)/gray.rows);
            if (overlap<tp_.phase_overlap) continue;
            double score=overlap*std::max(.05,a.quality)/(1+age*30);
            if (score>best_score) { best=i; best_score=score; best_hint=guess; }
        }
        if (best>=0) {
            const PhaseAnchor &a=phase_anchors[best];
            MaskedPhaseState trial=a.state;
            trial.previous=a.state.previous.clone();
            MaskedPhaseResult bridge;
            ms+=masked_phase_update(trial,gray,focal,valid_imu,
                                    valid_imu?imu->roll:0,valid_imu?imu->pitch:0,yaw,bridge,0,best_hint,spot);
            if (bridge.ready && bridge.accepted) {
                result=bridge; recovered=1; span=phase_frame-a.frame; measured_dt=t-a.time;
                origin_x=a.x; origin_y=a.y;
            }
        }
    }
    st.guess.dx=hint.x; st.guess.dy=hint.y;
    st.phase_min_response=result.min_response;
    st.phase={result.ready,(float)result.delta.x,(float)result.delta.y,(float)result.response,
              (float)result.overlap,(float)result.crop,(float)result.psr,(float)ms,(float)result.reference_yaw};
    st.m=Motion(); st.m.dx=result.delta.x; st.m.dy=result.delta.y;
    st.initialized=!result.ready; st.imu=valid_imu; st.dt=dt;
    st.noise=-1; // Анализатор условий в фазовом режиме не запускался.
    st.ok=result.accepted; st.mode=st.ok?TM_OK:TM_LOST;
    st.vx=st.vy=st.vth=0; st.psi=yaw;
    st.ref_why=st.initialized?"phase-init":recovered?"phase-recov":"phase-pair";
    st.ref_age=span;
    if (st.initialized) st.refs++;
    if (st.ok) {
        double c=cos(result.reference_yaw), s=sin(result.reference_yaw);
        // Опора может быть старше уже учтённого движения: ставим целевую позицию,
        // а не прибавляем весь мост к текущей позиции второй раз.
        st.X=origin_x-(c*result.delta.x-s*result.delta.y);
        st.Y=origin_y-(s*result.delta.x+c*result.delta.y);
        if (measured_dt>0) {
            phase_rate=cv::Point2d(st.X-origin_x,st.Y-origin_y)*(1/measured_dt);
            phase_rate_time=t; phase_rate_samples++;
        }
        if (measured_dt>0) { st.vx=result.delta.x/measured_dt; st.vy=result.delta.y/measured_dt; }
        st.frames_ok++;
    } else st.frames_lost++;
    if (st.ok || st.initialized) {
        // copyTo внутри следующей корреляции не должен перезаписать сохранённую опору.
        PhaseAnchor &a=phase_anchors[phase_anchor_write];
        a.state=phase_state; a.state.previous=phase_state.previous.clone();
        a.time=t; a.x=st.X; a.y=st.Y; a.frame=phase_frame;
        a.quality=st.ok?result.response:.05;
        phase_anchor_write=(phase_anchor_write+1)%PHASE_ANCHORS;
    }
}

// ---- Снимок для рисования из другого потока ----
static pthread_mutex_t      snap_mtx = PTHREAD_MUTEX_INITIALIZER;  ///< защищает снимок
static std::vector<RefPoint> snap_rp;   ///< точки на момент tracker_snapshot()
static TrackerState         snap_st;    ///< состояние на момент tracker_snapshot()

void tracker_snapshot(void)
{
    pthread_mutex_lock(&snap_mtx);
    snap_rp = rp;
    snap_st = st;
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_get_snapshot(TrackerState &s, std::vector<TrackerDrawPoint> &pts)
{
    pthread_mutex_lock(&snap_mtx);
    s = snap_st;
    pts.resize(snap_rp.size());
    for (size_t i = 0; i < snap_rp.size(); i++) {
        pts[i].id = snap_rp[i].id;
        pts[i].q = snap_rp[i].q;
        pts[i].found = snap_rp[i].found;
        pts[i].inl = snap_rp[i].inl;
        pts[i].trail = snap_rp[i].trail;
    }
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_set_snapshot(const TrackerState &s, const std::vector<TrackerDrawPoint> &pts)
{
    pthread_mutex_lock(&snap_mtx);
    snap_st = s;
    snap_rp.resize(pts.size());
    for (size_t i = 0; i < pts.size(); i++) {
        snap_rp[i].id = pts[i].id;
        snap_rp[i].q = pts[i].q;
        snap_rp[i].found = pts[i].found;
        snap_rp[i].inl = pts[i].inl;
        snap_rp[i].trail = pts[i].trail;
    }
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_draw(Overlay &ov)
{
    pthread_mutex_lock(&snap_mtx);
    const std::vector<RefPoint> &rp = snap_rp;      // рисуем снимок, а не живые точки
    int t = ov.y.cols >= 1280 ? 2 : 1;              // толщина линий
    int r = ov.y.cols / 240;                        // радиус точки: 8 px на 1920
    float w = ov.y.cols / ov.scale, h = ov.y.rows / ov.scale;   // размер кадра алгоритма

    if (snap_st.algorithm==VO_PHASE) {
        // Вектор движения камеры в осях предыдущего кадра: противоположен сдвигу текстуры.
        if (snap_st.phase.ready && !snap_st.no_height) {
            cv::Point2f a(w/2,h/2), d(-snap_st.phase.dx,-snap_st.phase.dy);
            double len=cv::norm(d), limit=.35*std::min(w,h);
            if (len>limit) d*=limit/len;
            cv::Point2f b=a+d;
            OvColor color=snap_st.ok?OV_YELLOW:OV_RED;
            ov_line(ov,a,b,color,t);
            if (len>1) {
                cv::Point2f u=d/(float)cv::norm(d), side(-u.y,u.x);
                ov_line(ov,b,b-u*8+side*4,color,t);
                ov_line(ov,b,b-u*8-side*4,color,t);
            }
            ov_circle(ov,a,3,OV_WHITE,1);
        }
        pthread_mutex_unlock(&snap_mtx);
        return;
    }

    // Сетка — тонкие белые линии.
    for (int c = 1; c < GRID_COLS; c++)
        ov_line(ov, cv::Point2f(w * c / GRID_COLS, 0), cv::Point2f(w * c / GRID_COLS, h), OV_WHITE, 1);
    for (int c = 1; c < GRID_ROWS; c++)
        ov_line(ov, cv::Point2f(0, h * c / GRID_ROWS), cv::Point2f(w, h * c / GRID_ROWS), OV_WHITE, 1);

    // Точки: зелёные — согласные, красные — найдены, но несогласны, белые маленькие — на этом
    // кадре не найдены (нарисованы там, где должны быть по оценке движения). За точкой — её хвост:
    // где она была последние TRAIL_LEN кадров (жёлтая ломаная).
    for (size_t i = 0; i < rp.size(); i++) {
        const std::vector<cv::Point2f> &tr = rp[i].trail;
        for (size_t j = 1; j < tr.size(); j++)
            ov_line(ov, tr[j - 1], tr[j], OV_YELLOW, t);
        if (rp[i].found)
            ov_circle(ov, rp[i].q, r, rp[i].inl ? OV_GREEN : OV_RED, t);
        else
            ov_circle(ov, rp[i].q, r / 2, OV_WHITE, 1);
    }
    pthread_mutex_unlock(&snap_mtx);
}

void tracker_text(Overlay &ov, int first)
{
    static const char *mode_name[] = { "OK", "PRED", "LOST" };
    static const OvColor mode_color[] = { OV_GREEN, OV_YELLOW, OV_RED };
    pthread_mutex_lock(&snap_mtx);
    TrackerState st = snap_st;                      // пишем снимок, а не живое состояние
    pthread_mutex_unlock(&snap_mtx);
    char text[128];
    if (st.algorithm==VO_PHASE) {
        snprintf(text,sizeof(text),"PHASE %s  IMU %s  %.2f ms",st.no_height?"NO_HEIGHT":st.initialized?"INIT":st.ok?(st.ref_age>1?"RECOVERED":"OK"):"LOST",st.imu?"ON":"OFF",st.phase.ms);
        ov_text(ov,first,text,st.ok?OV_GREEN:OV_RED);
        snprintf(text,sizeof(text),"texture dx %+.2f dy %+.2f px | camera arrow = -texture",st.phase.dx,st.phase.dy);
        ov_text(ov,first+1,text,OV_WHITE);
        snprintf(text,sizeof(text),"response %.3f  overlap %.2f  crop %.2f  PSR %.1f",st.phase.response,st.phase.overlap,st.phase.crop,st.phase.psr);
        ov_text(ov,first+2,text,OV_GREEN);
        snprintf(text,sizeof(text),"path X %+.1f Y %+.1f px  psi %+.2f deg",st.X,st.Y,st.psi*180/M_PI);
        ov_text(ov,first+3,text,OV_YELLOW);
        snprintf(text,sizeof(text),"ok %d pred %d lost %d | %s span %d",st.frames_ok,st.frames_pred,st.frames_lost,
                 st.ok?"accepted": "no displacement",st.ref_age);
        ov_text(ov,first+4,text,OV_WHITE);
        return;
    }
    snprintf(text, sizeof(text), "pts %d  klt %d  inl %d  cells %d  %s  (v %+.0f %+.0f px/s)",
             st.points, st.tracked, st.m.inliers, st.cells,
             st.no_height?"NO_HEIGHT":st.initialized?"INIT":mode_name[st.mode], st.vx, st.vy);
    ov_text(ov, first, text, mode_color[st.mode]);
    static const char *coarse_name[] = { "-", "ok", "fail" };
    snprintf(text, sizeof(text), "ref->cur dx %+.2f dy %+.2f rot %+.3f rms %.2f | guess %+.0f %+.0f | coarse %s %.1fms",
             st.m.dx, st.m.dy, st.m.theta * 180 / M_PI, st.m.rms, st.guess.dx, st.guess.dy,
             coarse_name[st.coarse], st.ms_coarse);
    ov_text(ov, first + 1, text, OV_GREEN);
    snprintf(text, sizeof(text), "path X %+.1f  Y %+.1f px  psi %+.2f deg  (ok %d, pred %d, lost %d)",
             st.X, st.Y, st.psi * 180 / M_PI, st.frames_ok, st.frames_pred, st.frames_lost);
    ov_text(ov, first + 2, text, OV_YELLOW);
    snprintf(text, sizeof(text), "ref #%d age %d (%s)  klt %.1f  ransac %.1f  fill %.1f (bg %.1f) ms  new %d",
             st.refs, st.ref_age, st.ref_why ? st.ref_why : "-", st.ms_klt, st.ms_ransac, st.ms_fill, st.ms_fill_bg,
             st.added);
    ov_text(ov, first + 3, text, OV_WHITE);
    snprintf(text, sizeof(text), "points search: feig %.2g  fdw %d  (auto: %s) | noise %.1f",
             st.feig, st.fdw, st.tune, st.noise);
    ov_text(ov, first + 4, text, OV_WHITE);
}
