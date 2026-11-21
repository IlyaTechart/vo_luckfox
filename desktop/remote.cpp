/**
 * @file remote.cpp
 * @brief Обмен «ноутбук ↔ плата» по TCP: соединение, приём/отправка, упаковка состояния трекера.
 */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <algorithm>
#include "remote.h"

#define RESULT_MAGIC 0x32524f56u    ///< 'VOR2' — результат с фазовой диагностикой.

/**
 * @brief Состояние трекера в виде для сети: только числа фиксированного размера.
 */
struct __attribute__((packed)) WireState {
    uint32_t magic;                 ///< RESULT_MAGIC
    uint32_t n_pts;                 ///< сколько точек следует за заголовком
    int32_t  points, tracked, cells, ok, mode, added, refs, ref_age, coarse, imu, pred_run;
    int32_t  frames_ok, frames_pred, frames_lost, fdw, inliers;
    float    m_dx, m_dy, m_theta, m_rms;
    float    g_dx, g_dy, g_theta;
    double   X, Y, psi, vx, vy, vth, dt;
    float    ms_klt, ms_ransac, ms_fill, ms_fill_bg, ms_coarse, ms_total, feig;
    int32_t  dropped;               ///< 1 — кадр пропущен (режим «как камера»), остальные поля не заполнены
    float    latency_ms;            ///< от съёмки кадра до начала обработки, мс
    float    noise;                 ///< шум кадра σ (анализатор условий), -1 — ещё нет
    int32_t algorithm, initialized, no_height; ///< Метод и причины отсутствия измерения.
    PhaseInfo phase;                ///< Диагностика фазовой пары.
    char     ref_why[12];           ///< причина последней смены опорного кадра
    char     tune[16];              ///< последнее действие автоподстройки
};

/**
 * @brief Точка для сети; за ней — n_trail пар float (x, y) хвоста.
 */
struct __attribute__((packed)) WirePoint {
    float   x, y;
    uint8_t found, inl, n_trail;
};

int remote_connect(const char *host, int port, int quiet)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    if (fd < 0 || inet_pton(AF_INET, host, &a.sin_addr) != 1 || connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
        if (!quiet) perror("remote_connect");
        if (fd >= 0) close(fd);
        return -1;
    }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));    // ответы маленькие — не копить их
    return fd;
}

int remote_accept(int port)
{
    int ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (bind(ls, (struct sockaddr *)&a, sizeof(a)) < 0 || listen(ls, 1) < 0) {
        perror("remote_accept");
        close(ls);
        return -1;
    }
    int fd = accept(ls, NULL, NULL);
    close(ls);                      // второе подключение не нужно
    if (fd < 0) { perror("accept"); return -1; }
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    int rcv = 4 << 20;              // большой буфер приёма — кадр 0,5 МБ приходит без простоев
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv));
    return fd;
}

int remote_recv(int fd, void *buf, size_t n)
{
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, (char *)buf + got, n - got, 0);
        if (r <= 0) return -1;
        got += r;
    }
    return 0;
}

int remote_send(int fd, const void *buf, size_t n)
{
    size_t sent = 0;
    while (sent < n) {
        ssize_t r = send(fd, (const char *)buf + sent, n - sent, MSG_NOSIGNAL);
        if (r <= 0) return -1;
        sent += r;
    }
    return 0;
}

int remote_send_result(int fd, const TrackerState &s, float ms_total, const std::vector<TrackerDrawPoint> &pts,
                       int dropped, float latency_ms)
{
    WireState w;
    memset(&w, 0, sizeof(w));
    w.magic = RESULT_MAGIC;
    w.dropped = dropped;
    w.latency_ms = latency_ms;
    if (dropped) return remote_send(fd, &w, sizeof(w));     // пропущенный кадр — только признак
    w.algorithm=s.algorithm; w.initialized=s.initialized; w.no_height=s.no_height; w.phase=s.phase;
    w.n_pts = (uint32_t)pts.size();
    w.points = s.points; w.tracked = s.tracked; w.cells = s.cells; w.ok = s.ok; w.mode = s.mode;
    w.added = s.added; w.refs = s.refs; w.ref_age = s.ref_age; w.coarse = s.coarse; w.imu = s.imu;
    w.pred_run = s.pred_run; w.frames_ok = s.frames_ok; w.frames_pred = s.frames_pred;
    w.frames_lost = s.frames_lost; w.fdw = s.fdw; w.inliers = s.m.inliers;
    w.m_dx = s.m.dx; w.m_dy = s.m.dy; w.m_theta = s.m.theta; w.m_rms = s.m.rms;
    w.g_dx = s.guess.dx; w.g_dy = s.guess.dy; w.g_theta = s.guess.theta;
    w.X = s.X; w.Y = s.Y; w.psi = s.psi; w.vx = s.vx; w.vy = s.vy; w.vth = s.vth; w.dt = s.dt;
    w.ms_klt = s.ms_klt; w.ms_ransac = s.ms_ransac; w.ms_fill = s.ms_fill; w.ms_fill_bg = s.ms_fill_bg;
    w.ms_coarse = s.ms_coarse; w.ms_total = ms_total; w.feig = s.feig; w.noise = s.noise;
    snprintf(w.ref_why, sizeof(w.ref_why), "%s", s.ref_why ? s.ref_why : "-");
    snprintf(w.tune, sizeof(w.tune), "%s", s.tune ? s.tune : "-");

    // Всё сообщение собираем в один буфер — одна отправка вместо сотен маленьких.
    std::vector<char> buf((const char *)&w, (const char *)&w + sizeof(w));
    for (size_t i = 0; i < pts.size(); i++) {
        WirePoint p = { pts[i].q.x, pts[i].q.y, (uint8_t)pts[i].found, (uint8_t)pts[i].inl,
                        (uint8_t)std::min<size_t>(pts[i].trail.size(), 255) };
        buf.insert(buf.end(), (const char *)&p, (const char *)&p + sizeof(p));
        for (int k = 0; k < p.n_trail; k++) {
            float xy[2] = { pts[i].trail[k].x, pts[i].trail[k].y };
            buf.insert(buf.end(), (const char *)xy, (const char *)xy + sizeof(xy));
        }
    }
    return remote_send(fd, buf.data(), buf.size());
}

int remote_recv_result(int fd, TrackerState &s, float &ms_total, std::vector<TrackerDrawPoint> &pts,
                       int *dropped, float *latency_ms)
{
    static char why[12], tune[16];  // сюда указывают s.ref_why и s.tune
    WireState w;
    if (remote_recv(fd, &w.magic, sizeof(w.magic)) < 0 || w.magic != RESULT_MAGIC ||
        remote_recv(fd, (char*)&w+4, sizeof(w)-4) < 0) return -1;
    if (dropped) *dropped = w.dropped;
    if (latency_ms) *latency_ms = w.latency_ms;
    if (w.dropped) return 0;        // пропущенный кадр: состояние трекера прежнее
    s = TrackerState();
    s.algorithm=w.algorithm; s.initialized=w.initialized; s.no_height=w.no_height; s.phase=w.phase;
    s.points = w.points; s.tracked = w.tracked; s.cells = w.cells; s.ok = w.ok; s.mode = (TrackMode)w.mode;
    s.added = w.added; s.refs = w.refs; s.ref_age = w.ref_age; s.coarse = w.coarse; s.imu = w.imu;
    s.pred_run = w.pred_run; s.frames_ok = w.frames_ok; s.frames_pred = w.frames_pred;
    s.frames_lost = w.frames_lost; s.fdw = w.fdw; s.m.inliers = w.inliers;
    s.m.dx = w.m_dx; s.m.dy = w.m_dy; s.m.theta = w.m_theta; s.m.rms = w.m_rms;
    s.guess.dx = w.g_dx; s.guess.dy = w.g_dy; s.guess.theta = w.g_theta;
    s.X = w.X; s.Y = w.Y; s.psi = w.psi; s.vx = w.vx; s.vy = w.vy; s.vth = w.vth; s.dt = w.dt;
    s.ms_klt = w.ms_klt; s.ms_ransac = w.ms_ransac; s.ms_fill = w.ms_fill; s.ms_fill_bg = w.ms_fill_bg;
    s.ms_coarse = w.ms_coarse; s.feig = w.feig; s.noise = w.noise;
    memcpy(why, w.ref_why, sizeof(why)); why[sizeof(why) - 1] = 0;
    memcpy(tune, w.tune, sizeof(tune)); tune[sizeof(tune) - 1] = 0;
    s.ref_why = why;
    s.tune = tune;
    ms_total = w.ms_total;
    pts.resize(w.n_pts);
    for (uint32_t i = 0; i < w.n_pts; i++) {
        WirePoint p;
        if (remote_recv(fd, &p, sizeof(p)) < 0) return -1;
        pts[i].id = 0;                      // номер точки по сети не передаётся (рисованию не нужен)
        pts[i].q = cv::Point2f(p.x, p.y);
        pts[i].found = p.found;
        pts[i].inl = p.inl;
        pts[i].trail.resize(p.n_trail);
        for (int k = 0; k < p.n_trail; k++) {
            float xy[2];
            if (remote_recv(fd, xy, sizeof(xy)) < 0) return -1;
            pts[i].trail[k] = cv::Point2f(xy[0], xy[1]);
        }
    }
    return 0;
}
