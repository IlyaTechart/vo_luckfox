/**
 * @file synth.cpp
 * @brief Реализация синтетического пролёта над снимком.
 *
 * Модель камеры — как настоящая: фокусное расстояние f (из поля зрения fov) и высота над землёй
 * H = масштаб · f (пикселей снимка). Камера закреплена на «самолёте» и смотрит вниз; самолёт
 * может поворачивать курс (ψ, вокруг вертикали), крениться (roll, вокруг оси нос-хвост) и задирать
 * нос (pitch). Пиксель кадра (u, v) — это луч d = R · K⁻¹ · (u, v, 1) (K — камера, R — повороты);
 * точка снимка — где луч упирается в землю: (x, y) + H · (d_x, d_y) / d_z. Это перспективное
 * преобразование (гомография), его делает cv::warpPerspective. Без наклонов оно сводится к
 * простому сдвигу и повороту картинки.
 *
 * Оси камеры: x — вправо по кадру (туда смотрит нос самолёта при --yaw-follow), y — вниз по кадру,
 * z — от камеры к земле. Оси снимка: x вправо, y вниз, z в землю.
 *
 * Траектория — «восьмёрка»: x = x0 + Ax·sin(ωt), y = y0 + Ay·sin(2ωt), ω = 2π / период.
 * При t = k·период самолёт ровно в начальной точке. Курс: либо покачивание ψ = Aψ·sin(ωt),
 * либо (--yaw-follow) по направлению полёта, как у самолёта. Крен в поворотах (--bank) —
 * пропорционален боковому ускорению (чем круче поворот, тем сильнее крен). Болтанка (--tilt) —
 * медленные случайные наклоны по тангажу и крену. Дрожание (--shake) — быстрые случайные сдвиги
 * и повороты курса.
 *
 * Случайные колебания (дрожание, болтанка) — сумма SHAKE_N синусоид со случайными частотами
 * (0,5…2 от заданной) и фазами; сумма весов = 1, поэтому размах не больше заданного.
 *
 * Истина — положение и курс самолёта. Наклон сдвигает картинку, хотя самолёт на месте: алгоритм
 * примет это за движение — это и есть ошибка, которую потом убирает гироскоп.
 *
 * Гироскоп (synth_imu) показывает истинные углы с ошибками настоящего датчика: ошибка масштаба
 * (угол·(1 ± gyro_scale %), знак по каждой оси случайный), шум и уход нуля курса (gyro_bias °/с).
 * Крен и тангаж в IMU поправляет акселерометр (по направлению силы тяжести), поэтому у них ухода
 * нуля нет; курс ничем не поправляется — его ошибка копится.
 */
#include <stdio.h>
#include <math.h>
#include <algorithm>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include "synth.h"

/**
 * @brief Положение самолёта (камеры) на снимке.
 */
struct Pose {
    double x, y;        ///< над какой точкой снимка камера, пикселей снимка
    double psi;         ///< курс, радианы
    double pitch, roll; ///< тангаж и крен, радианы
};

static cv::Mat     map_img;         ///< снимок (серый, края обрезаны)
static SynthParams P;               ///< параметры
static double      mx0, my0;        ///< центр «восьмёрки» на снимке
static double      ax, ay, apsi;    ///< размахи по x, y (пикселей снимка) и покачивания курса (радианы)
static double      focal;           ///< фокусное расстояние камеры, пикселей кадра
static double      height;          ///< высота над землёй, пикселей снимка (= масштаб · f)
static double      alat_max;        ///< наибольшее боковое ускорение на «восьмёрке» (для крена)
static char        info[640];       ///< описание траектории
static double      g_scale[3];      ///< ошибки масштаба гироскопа по осям: крен, тангаж, курс (доли)
static cv::RNG     g_rng;           ///< случайные числа шума гироскопа
static double      yaw_prev = 0;    ///< прошлый истинный курс от начала (для непрерывности через ±180°)

#define SHAKE_N 4                   ///< сколько синусоид в случайном колебании (по каждой оси)
#define AX_N    5                   ///< оси колебаний: 0 x, 1 y, 2 ψ (дрожание), 3 тангаж, 4 крен (болтанка)
static double sh_f[AX_N][SHAKE_N], sh_ph[AX_N][SHAKE_N], sh_w[AX_N][SHAKE_N];  ///< частоты (рад/с), фазы, веса

/**
 * @brief Случайное колебание по оси axis в момент t, от −1 до 1.
 */
static double shake_at(int axis, double t)
{
    double v = 0;
    for (int k = 0; k < SHAKE_N; k++) v += sh_w[axis][k] * sin(sh_f[axis][k] * t + sh_ph[axis][k]);
    return v;
}

/**
 * @brief «Восьмёрка» без колебаний: положение, скорость и ускорение (пикселей снимка, /с, /с²).
 */
static void base_path(double t, double &x, double &y, double &vx, double &vy, double &axx, double &ayy)
{
    double w = 2 * M_PI / P.period;
    x = mx0 + ax * sin(w * t);
    y = my0 + ay * sin(2 * w * t);
    vx = ax * w * cos(w * t);
    vy = 2 * ay * w * cos(2 * w * t);
    axx = -ax * w * w * sin(w * t);
    ayy = -4 * ay * w * w * sin(2 * w * t);
}

/**
 * @brief Боковое ускорение (поперёк направления полёта): > 0 — поворот вправо по ходу.
 */
static double lateral_acc(double vx, double vy, double axx, double ayy)
{
    double v = hypot(vx, vy);
    return v > 1e-9 ? (vx * ayy - vy * axx) / v : 0;
}

/**
 * @brief Положение самолёта в момент t (с колебаниями, курсом и наклонами).
 */
static Pose pose_at(double t)
{
    double x, y, vx, vy, axx, ayy;
    base_path(t, x, y, vx, vy, axx, ayy);
    double w = 2 * M_PI / P.period, d2r = M_PI / 180;
    Pose p;
    p.x = x + P.shake * P.scale * shake_at(0, t);
    p.y = y + P.shake * P.scale * shake_at(1, t);
    // Курс: по направлению полёта (нос — вдоль скорости) или покачивание.
    double base_psi = P.yaw_follow ? atan2(vy, vx) : apsi * sin(w * t);
    p.psi = base_psi + P.shake_rot * d2r * shake_at(2, t);
    // Крен в повороте — внутрь поворота, пропорционально боковому ускорению; плюс болтанка.
    double bank = alat_max > 0 ? P.bank * d2r * lateral_acc(vx, vy, axx, ayy) / alat_max : 0;
    p.roll = bank + P.tilt * d2r * shake_at(4, t);
    p.pitch = P.tilt * d2r * shake_at(3, t);
    return p;
}

double synth_lap_length_px()
{
    // Интегрируем модуль скорости базовой траектории за период без вибрации камеры.
    constexpr int samples = 4096;
    const double dt = P.period / samples;
    double length = 0;
    for (int i = 0; i < samples; ++i) {
        double x, y, vx, vy, axx, ayy;
        base_path((i + 0.5) * dt, x, y, vx, vy, axx, ayy);
        length += hypot(vx, vy) * dt;
    }
    return length / P.scale;
}

int synth_open(const char *path, const SynthParams &p)
{
    P = p;
    cv::Mat img = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (img.empty()) { fprintf(stderr, "synth: cannot read %s\n", path); return -1; }
    cv::Rect r(p.crop[2], p.crop[0], img.cols - p.crop[2] - p.crop[3], img.rows - p.crop[0] - p.crop[1]);
    if (r.width <= 0 || r.height <= 0) { fprintf(stderr, "synth: crop too big\n"); return -1; }
    map_img = img(r).clone();

    // Камера: f из горизонтального поля зрения; высота — та, при которой пиксель кадра = scale пикселей снимка.
    focal = p.w / 2.0 / tan(p.fov_deg * M_PI / 360);
    height = p.scale * focal;

    // Гироскоп: ошибка масштаба ± gyro_scale % со случайным знаком по каждой оси.
    cv::RNG grng(p.seed + 1000);
    for (int a = 0; a < 3; a++) g_scale[a] = p.gyro_scale / 100 * (grng.uniform(0, 2) ? 1 : -1);
    g_rng = cv::RNG(p.seed + 2000);
    yaw_prev = 0;

    // Случайные колебания: частоты, фазы и веса (сумма весов = 1, чтобы размах не превышал заданный).
    cv::RNG rng(p.seed);
    for (int a = 0; a < AX_N; a++) {
        double base = a < 3 ? p.shake_hz : p.tilt_hz, sum = 0;
        for (int k = 0; k < SHAKE_N; k++) {
            sh_f[a][k] = 2 * M_PI * base * rng.uniform(0.5, 2.0);
            sh_ph[a][k] = rng.uniform(0.0, 2 * M_PI);
            sh_w[a][k] = rng.uniform(0.2, 1.0);
            sum += sh_w[a][k];
        }
        for (int k = 0; k < SHAKE_N; k++) sh_w[a][k] /= sum;
    }

    // Сколько места на снимке занимает кадр (полуразмеры): поворот + наклон (кадр съезжает на
    // H·tg(наклона) и растягивается) + дрожание. По остатку подбираются размахи «восьмёрки».
    double hw = p.w / 2.0 * p.scale, hh = p.h / 2.0 * p.scale, ex, ey;
    if (p.yaw_follow) {
        ex = ey = hypot(hw, hh);                    // курс любой — берём полудиагональ
    } else {
        double a = (p.rot_deg + p.shake_rot) * M_PI / 180;
        ex = hw * cos(a) + hh * sin(a);
        ey = hw * sin(a) + hh * cos(a);
    }
    double tilt_max = (fabs(p.tilt) + fabs(p.bank)) * M_PI / 180;
    double tilt_extra = height * tan(tilt_max) * 1.5;
    mx0 = map_img.cols / 2.0;
    my0 = map_img.rows / 2.0;
    ax = (mx0 - ex - tilt_extra - 2 - p.shake * p.scale) * p.size;
    ay = (my0 - ey - tilt_extra - 2 - p.shake * p.scale) * p.size;
    apsi = p.rot_deg * M_PI / 180;
    if (ax <= 0 || ay <= 0) {
        fprintf(stderr, "synth: map %dx%d is too small for camera %dx%d (scale %.2f, tilt %.1f deg%s)\n",
                map_img.cols, map_img.rows, p.w, p.h, p.scale, (fabs(p.tilt) + fabs(p.bank)),
                p.yaw_follow ? ", yaw-follow needs room for any heading" : "");
        return -1;
    }

    // Наибольшее боковое ускорение на круге — чтобы крен в самом крутом повороте был ровно bank.
    alat_max = 0;
    for (int i = 0; i < 1000; i++) {
        double x, y, vx, vy, axx, ayy;
        base_path(p.period * i / 1000.0, x, y, vx, vy, axx, ayy);
        alat_max = std::max(alat_max, fabs(lateral_acc(vx, vy, axx, ayy)));
    }

    double w = 2 * M_PI / p.period;
    snprintf(info, sizeof(info), "map %dx%d, figure-8 %.0fx%.0f map px, %s, period %.1f s, "
             "max speed %.0f px/s (%.1f px/frame), blur %.2f, noise %.1f, shake +-%.1f px +-%.2f deg at ~%.0f Hz, "
             "fov %.0f deg (1 deg of tilt = %.1f px image shift), bank %.1f deg, tilt +-%.1f deg at ~%.1f Hz",
             map_img.cols, map_img.rows, 2 * ax, 2 * ay,
             p.yaw_follow ? "heading follows flight" : cv::format("rot +-%.1f deg", p.rot_deg).c_str(), p.period,
             sqrt(ax * ax + 4 * ay * ay) * w / p.scale, sqrt(ax * ax + 4 * ay * ay) * w / p.scale / p.fps,
             p.blur, p.noise, p.shake, p.shake_rot, p.shake_hz,
             p.fov_deg, focal * tan(M_PI / 180), p.bank, p.tilt, p.tilt_hz);
    return 0;
}

/**
 * @brief Сделать кадр при положении p, без смаза и шума.
 */
static void render_pose(const Pose &p, cv::Mat &out)
{
    // K⁻¹: пиксель кадра → направление луча в осях камеры.
    double cx = P.w / 2.0, cy = P.h / 2.0;
    cv::Matx33d Kinv(1 / focal, 0, -cx / focal,
                     0, 1 / focal, -cy / focal,
                     0, 0, 1);
    // R: оси камеры → оси снимка. Сначала крен (вокруг x — оси нос-хвост), потом тангаж (вокруг y),
    // потом курс (вокруг z — вертикали).
    double cr = cos(p.roll), sr = sin(p.roll), cp = cos(p.pitch), sp = sin(p.pitch), cs = cos(p.psi), ss = sin(p.psi);
    cv::Matx33d Rx(1, 0, 0, 0, cr, -sr, 0, sr, cr);
    cv::Matx33d Ry(cp, 0, sp, 0, 1, 0, -sp, 0, cp);
    cv::Matx33d Rz(cs, -ss, 0, ss, cs, 0, 0, 0, 1);
    // M: луч (d_x, d_y, d_z) → точка земли (x + H·d_x/d_z, y + H·d_y/d_z) в однородных координатах.
    cv::Matx33d M(height, 0, p.x,
                  0, height, p.y,
                  0, 0, 1);
    cv::Matx33d Hm = M * Rz * Ry * Rx * Kinv;
    cv::warpPerspective(map_img, out, cv::Mat(Hm), cv::Size(P.w, P.h), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP,
                        cv::BORDER_REFLECT);
}

void synth_render(double t, cv::Mat &gray)
{
    if (P.blur <= 0) {
        render_pose(pose_at(t), gray);
    } else {
        // Смаз: камера за время выдержки успевает сдвинуться — усредняем кадры в нескольких
        // положениях на этом отрезке времени (как и делает сенсор, накапливая свет).
        const int K = std::max(2, P.blur_k);
        cv::Mat acc = cv::Mat::zeros(P.h, P.w, CV_32F), one;
        for (int k = 0; k < K; k++) {
            double tk = t - P.blur / P.fps * (k / (double)(K - 1) - 0.5);
            render_pose(pose_at(tk), one);
            cv::accumulate(one, acc);
        }
        acc.convertTo(gray, CV_8U, 1.0 / K);
    }
    if (P.noise > 0) {
        cv::Mat n(P.h, P.w, CV_16S);
        cv::randn(n, 0, P.noise);
        cv::Mat g16;
        gray.convertTo(g16, CV_16S);
        g16 += n;
        g16.convertTo(gray, CV_8U);
    }
}

SynthPose synth_truth(double t)
{
    Pose s = pose_at(0), p = pose_at(t);
    // Сдвиг на снимке → в осях первого кадра камеры (повернуть на −ψ₀) и в пиксели камеры (÷ s).
    double dx = p.x - s.x, dy = p.y - s.y, c = cos(-s.psi), sn = sin(-s.psi);
    SynthPose r;
    r.x = (c * dx - sn * dy) / P.scale;
    r.y = (sn * dx + c * dy) / P.scale;
    r.psi = p.psi - s.psi;
    r.roll = p.roll;
    r.pitch = p.pitch;
    return r;
}

SynthImu synth_imu(double t)
{
    Pose s = pose_at(0), p = pose_at(t);
    // Истинный курс от начала — непрерывный (atan2 скачет через ±180°, гироскоп — нет).
    double yaw = p.psi - s.psi;
    yaw = yaw_prev + remainder(yaw - yaw_prev, 2 * M_PI);
    yaw_prev = yaw;
    double n = P.gyro_noise * M_PI / 180;
    SynthImu r;
    r.roll = p.roll * (1 + g_scale[0]) + g_rng.gaussian(n);
    r.pitch = p.pitch * (1 + g_scale[1]) + g_rng.gaussian(n);
    r.yaw = yaw * (1 + g_scale[2]) + g_rng.gaussian(n) + P.gyro_bias * M_PI / 180 * t;
    return r;
}

double synth_focal(void)
{
    return focal;
}

const char *synth_info(void)
{
    return info;
}
