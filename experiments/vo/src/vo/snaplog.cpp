/**
 * @file snaplog.cpp
 * @brief Журнал снимков трекера points.bin (см. snaplog.h): запись на плате, чтение на ПК.
 */
#include "../record/record_io.h"
#include <string.h>
#include <unistd.h>
#include <math.h>
#include "snaplog.h"

#define SNAP_REC_V2 0x32524e53u ///< Маркер записи с фазовой диагностикой.
/** @brief Добавочные поля записи версии 2, без указателей и double. */
struct SnapAlgorithm {
    int32_t algorithm, initialized, no_height; ///< Метод и состояние пары.
    PhaseInfo phase; ///< Измерение фазы.
};

static FILE *snap_f = NULL;     ///< открытый журнал (запись) или NULL

int snaplog_open(const char *path, int w, int h)
{
    snap_f = record_open(path, "wb");
    if (!snap_f) return -1;
    SnapFileHdr hd = { SNAP_MAGIC, 2, (uint16_t)w, (uint16_t)h, 0 };
    fwrite(&hd, sizeof(hd), 1, snap_f);
    return 0;
}

void snaplog_write(int frame, int rec, double t, const SnapExtra &ex)
{
    if (!snap_f) return;
    // Снимок трекера: те же данные, по которым рисуется отладочное видео (хвосты не пишем — дорого).
    static TrackerState s;
    static std::vector<TrackerDrawPoint> pts;
    tracker_snapshot();
    tracker_get_snapshot(s, pts);

    SnapRec r;
    memset(&r, 0, sizeof(r));
    r.magic = SNAP_REC_V2;
    r.frame = (uint32_t)frame;
    r.rec = (uint8_t)rec;
    r.n_pts = (uint16_t)(pts.size() < 65535 ? pts.size() : 65535);
    r.t = t;
    r.points = s.points; r.tracked = s.tracked; r.cells = s.cells; r.ok = s.ok; r.mode = s.mode;
    r.added = s.added; r.refs = s.refs; r.ref_age = s.ref_age; r.coarse = s.coarse; r.imu = s.imu;
    r.pred_run = s.pred_run; r.frames_ok = s.frames_ok; r.frames_pred = s.frames_pred;
    r.frames_lost = s.frames_lost; r.fdw = s.fdw; r.inliers = s.m.inliers;
    r.m_dx = s.m.dx; r.m_dy = s.m.dy; r.m_theta = s.m.theta; r.m_rms = s.m.rms;
    r.g_dx = s.guess.dx; r.g_dy = s.guess.dy; r.g_theta = s.guess.theta;
    r.X = s.X; r.Y = s.Y; r.psi = s.psi; r.vx = s.vx; r.vy = s.vy; r.vth = s.vth; r.dt = s.dt;
    r.ms_klt = s.ms_klt; r.ms_ransac = s.ms_ransac; r.ms_fill = s.ms_fill; r.ms_fill_bg = s.ms_fill_bg;
    r.ms_coarse = s.ms_coarse; r.feig = s.feig; r.noise = s.noise;
    snprintf(r.ref_why, sizeof(r.ref_why), "%s", s.ref_why ? s.ref_why : "-");
    snprintf(r.tune, sizeof(r.tune), "%s", s.tune ? s.tune : "-");
    r.fps = ex.fps; r.ms_prep = ex.ms_prep; r.ms_vo = ex.ms_vo;
    r.tk_x = ex.tk_x; r.tk_y = ex.tk_y; r.tk_dist = ex.tk_dist; r.tk_h = ex.tk_h;
    r.roll = ex.roll; r.pitch = ex.pitch; r.alt_rel = ex.alt_rel;
    fwrite(&r, sizeof(r), 1, snap_f);
    SnapAlgorithm alg={s.algorithm,s.initialized,s.no_height,s.phase};
    fwrite(&alg,sizeof(alg),1,snap_f);

    // Точки одним блоком (один fwrite вместо сотни маленьких).
    static std::vector<SnapPt> buf;
    buf.resize(r.n_pts);
    for (int i = 0; i < r.n_pts; i++) {
        float x = pts[i].q.x * 8, y = pts[i].q.y * 8;
        buf[i].x8 = (int16_t)(x < -32767 ? -32767 : x > 32767 ? 32767 : lrintf(x));  // точка может уйти за кадр
        buf[i].y8 = (int16_t)(y < -32767 ? -32767 : y > 32767 ? 32767 : lrintf(y));
        buf[i].id = (uint16_t)pts[i].id;
        buf[i].flags = (uint8_t)((pts[i].found ? 1 : 0) | (pts[i].inl ? 2 : 0));
    }
    if (r.n_pts) fwrite(buf.data(), sizeof(SnapPt), r.n_pts, snap_f);
}

void snaplog_sync(void)
{
    if (!snap_f) return;
    record_flush(snap_f);
}

void snaplog_close(void)
{
    if (!snap_f) return;
    snaplog_sync();
    fclose(snap_f);
    snap_f = NULL;
}

FILE *snaplog_read_open(const char *path, int &w, int &h)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    SnapFileHdr hd;
    if (fread(&hd, sizeof(hd), 1, f) != 1 || hd.magic != SNAP_MAGIC || (hd.version != 1 && hd.version != 2)) {
        fclose(f);
        return NULL;
    }
    w = hd.frame_w;
    h = hd.frame_h;
    return f;
}

int snaplog_read(FILE *f, SnapFrame &out)
{
    static char why[12], tune[16];      // сюда указывают out.s.ref_why и out.s.tune
    SnapRec r;
    if (fread(&r, sizeof(r), 1, f) != 1 || (r.magic != SNAP_REC_MAGIC && r.magic != SNAP_REC_V2)) return 0;
    out.frame = (int)r.frame;
    out.rec = r.rec;
    out.t = r.t;
    TrackerState &s = out.s;
    s = TrackerState();
    if (r.magic==SNAP_REC_V2) {
        SnapAlgorithm alg;
        if (fread(&alg,sizeof(alg),1,f)!=1) return 0;
        s.algorithm=alg.algorithm; s.initialized=alg.initialized; s.no_height=alg.no_height; s.phase=alg.phase;
    }
    s.points = r.points; s.tracked = r.tracked; s.cells = r.cells; s.ok = r.ok; s.mode = (TrackMode)r.mode;
    s.added = r.added; s.refs = r.refs; s.ref_age = r.ref_age; s.coarse = r.coarse; s.imu = r.imu;
    s.pred_run = r.pred_run; s.frames_ok = r.frames_ok; s.frames_pred = r.frames_pred;
    s.frames_lost = r.frames_lost; s.fdw = r.fdw; s.m.inliers = r.inliers;
    s.m.dx = r.m_dx; s.m.dy = r.m_dy; s.m.theta = r.m_theta; s.m.rms = r.m_rms;
    s.guess.dx = r.g_dx; s.guess.dy = r.g_dy; s.guess.theta = r.g_theta;
    s.X = r.X; s.Y = r.Y; s.psi = r.psi; s.vx = r.vx; s.vy = r.vy; s.vth = r.vth; s.dt = r.dt;
    s.ms_klt = r.ms_klt; s.ms_ransac = r.ms_ransac; s.ms_fill = r.ms_fill; s.ms_fill_bg = r.ms_fill_bg;
    s.ms_coarse = r.ms_coarse; s.feig = r.feig; s.noise = r.noise;
    memcpy(why, r.ref_why, sizeof(why)); why[sizeof(why) - 1] = 0;
    memcpy(tune, r.tune, sizeof(tune)); tune[sizeof(tune) - 1] = 0;
    s.ref_why = why;
    s.tune = tune;
    out.ex.fps = r.fps; out.ex.ms_prep = r.ms_prep; out.ex.ms_vo = r.ms_vo;
    out.ex.tk_x = r.tk_x; out.ex.tk_y = r.tk_y; out.ex.tk_dist = r.tk_dist; out.ex.tk_h = r.tk_h;
    out.ex.roll = r.roll; out.ex.pitch = r.pitch; out.ex.alt_rel = r.alt_rel;

    static std::vector<SnapPt> buf;
    buf.resize(r.n_pts);
    if (r.n_pts && fread(buf.data(), sizeof(SnapPt), r.n_pts, f) != r.n_pts) return 0;  // оборванная запись
    out.pts.resize(r.n_pts);
    for (int i = 0; i < r.n_pts; i++) {
        out.pts[i].id = buf[i].id;
        out.pts[i].q = cv::Point2f(buf[i].x8 / 8.0f, buf[i].y8 / 8.0f);
        out.pts[i].found = buf[i].flags & 1;
        out.pts[i].inl = (buf[i].flags >> 1) & 1;
        out.pts[i].trail.clear();
    }
    return 1;
}
