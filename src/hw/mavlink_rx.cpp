/**
 * @file mavlink_rx.cpp
 * @brief Приём MAVLink с полётного контроллера по UART (см. mavlink_rx.h): поток чтения, разбор пакетов,
 *        журнал mav.csv, запрос нужных сообщений у контроллера.
 *
 * Пакет MAVLink v2: 0xFD, длина, флаги ×2, номер, система, компонент, тип (3 байта), данные, CRC (2 байта)
 * [+13 байт подписи, если флаг 0x01]. v1: 0xFE, длина, номер, система, компонент, тип (1 байт), данные, CRC.
 * CRC — CRC-16/X.25 по всему после стартового байта и ещё по одному байту CRC_EXTRA, своему для каждого типа
 * (он «запечатывает» раскладку полей: старая/чужая версия сообщения не пройдёт проверку). В v2 нули в конце
 * данных отрезаются — перед разбором данные дополняются нулями до полной длины.
 * Числа в пакете — little-endian, как и у процессора платы и ПК, поэтому поля читаются memcpy по смещению.
 */
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <math.h>
#include <pthread.h>
#include "mavlink_rx.h"

#define MAV_STX2        0xFD    ///< начало пакета MAVLink v2
#define MAV_STX1        0xFE    ///< начало пакета MAVLink v1
#define MAV_BUF         1024    ///< буфер разбора, байт (пакет — не больше 280)
#define MY_SYSID        255     ///< наш номер системы в запросах (как у наземной станции)
#define MY_COMPID       190     ///< наш номер компонента
#define REQ_EVERY       3.0     ///< не чаще раза в столько секунд слать запросы потока сообщений
#define ATT_STALE       2.0     ///< ATTITUDE не было столько секунд — попросить снова

// Номера сообщений и их CRC_EXTRA (из определений MAVLink common.xml; проверено по pymavlink).
#define ID_HEARTBEAT    0
#define ID_SYSTEM_TIME  2
#define ID_GPS_RAW_INT  24
#define ID_ATTITUDE     30
#define ID_GLOBAL_POS   33
#define ID_VFR_HUD      74
#define ID_COMMAND_LONG 76
#define CMD_SET_MESSAGE_INTERVAL 511    ///< MAV_CMD_SET_MESSAGE_INTERVAL: param1 — тип, param2 — период, мкс

static MavState        ms;                  ///< состояние (под ms_mtx)
static pthread_mutex_t ms_mtx = PTHREAD_MUTEX_INITIALIZER;
static FILE           *log_f = NULL;        ///< журнал mav.csv или NULL
static float           roll_k = 1.0f;       ///< знак крена (mav_set_signs, ключ -mav-roll-sign)
static float           pitch_k = 1.0f;      ///< знак тангажа (ключ -mav-pitch-sign)
static double          log_sync = 0;        ///< когда журнал последний раз сбрасывался на диск
static int             fd = -1;             ///< порт
static int             is_tty = 0;          ///< 1 — настоящий последовательный порт (можно писать запросы)
static volatile int    stop_rx = 0;         ///< 1 — потоку пора выходить
static pthread_t       rx_tid;              ///< поток приёма
static int             rx_on = 0;           ///< 1 — поток запущен
static unsigned char   buf[MAV_BUF];        ///< ещё не разобранные байты
static int             buf_n = 0;           ///< сколько их
static unsigned char   tx_seq = 0;          ///< номер нашего пакета
static double          t_req = 0;           ///< когда последний раз слали запросы

/**
 * @brief Время по CLOCK_MONOTONIC, с (те же часы, что метки кадров камеры).
 */
static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/**
 * @brief CRC_EXTRA для типа сообщения; -1 — тип нам неизвестен (контрольную сумму не проверить).
 */
static int crc_extra(unsigned id)
{
    switch (id) {
    case ID_HEARTBEAT:    return 50;
    case ID_SYSTEM_TIME:  return 137;
    case ID_GPS_RAW_INT:  return 24;
    case ID_ATTITUDE:     return 39;
    case ID_GLOBAL_POS:   return 104;
    case ID_VFR_HUD:      return 20;
    case ID_COMMAND_LONG: return 152;
    default:              return -1;
    }
}

/**
 * @brief Добавить байт к CRC-16/X.25 (MCRF4XX), как в библиотеке MAVLink.
 */
static uint16_t crc_acc(uint16_t crc, uint8_t b)
{
    uint8_t t = b ^ (uint8_t)(crc & 0xFF);
    t ^= (uint8_t)(t << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

/// Прочитать число из данных пакета по смещению (little-endian — как у процессора).
template <typename T> static T get(const uint8_t *p, int off) { T v; memcpy(&v, p + off, sizeof(T)); return v; }

/**
 * @brief Записать строку журнала (под ms_mtx). Пустые поля — у сообщений, где этих величин нет.
 */
static void log_line(double t, const char *msg, const char *fields)
{
    if (!log_f) return;
    fprintf(log_f, "%.4f,%s,%s\n", t, msg, fields);
    if (t - log_sync >= 1.0) {      // раз в секунду — на диск: питание в полёте может пропасть в любой момент
        fflush(log_f);
        fsync(fileno(log_f));
        log_sync = t;
    }
}

/**
 * @brief Обработать проверенный пакет: обновить состояние и журнал.
 * @param id     тип сообщения
 * @param sysid  номер системы отправителя
 * @param p      данные, дополненные нулями до 64 байт
 */
static void handle(unsigned id, int sysid, const uint8_t *p)
{
    double t = mono();
    char f[256];
    pthread_mutex_lock(&ms_mtx);
    ms.n_msgs++;
    switch (id) {
    case ID_HEARTBEAT: {
        int type = p[4], autopilot = p[5];
        // Контроллер — не наземная станция (тип 6) и не «нет автопилота» (8).
        if (!ms.sysid && type != 6 && autopilot != 8) ms.sysid = sysid;
        break;
    }
    case ID_ATTITUDE:
        ms.t_att = t;
        ms.roll = roll_k * get<float>(p, 4);       // знак — по настройке: контроллер может стоять повёрнутым
        ms.pitch = pitch_k * get<float>(p, 8);
        ms.yaw = get<float>(p, 12);
        ms.n_att++;
        snprintf(f, sizeof(f), "%.3f,%.3f,%.3f,,,,,,,,,,,,,", ms.roll * 180 / M_PI, ms.pitch * 180 / M_PI,
                 ms.yaw * 180 / M_PI);
        log_line(t, "ATT", f);
        break;
    case ID_GLOBAL_POS:
        ms.t_pos = t;
        ms.lat = get<int32_t>(p, 4) * 1e-7;
        ms.lon = get<int32_t>(p, 8) * 1e-7;
        ms.alt_msl = get<int32_t>(p, 12) * 1e-3f;
        ms.alt_rel = get<int32_t>(p, 16) * 1e-3f;
        ms.vn = get<int16_t>(p, 20) * 0.01f;
        ms.ve = get<int16_t>(p, 22) * 0.01f;
        ms.vd = get<int16_t>(p, 24) * 0.01f;
        snprintf(f, sizeof(f), ",,,%.2f,%.2f,%.7f,%.7f,%.2f,%.2f,%.2f,,,,,,", ms.alt_rel, ms.alt_msl, ms.lat, ms.lon,
                 ms.vn, ms.ve, ms.vd);
        log_line(t, "POS", f);
        break;
    case ID_VFR_HUD:
        ms.t_hud = t;
        ms.airspeed = get<float>(p, 0);
        ms.groundspeed = get<float>(p, 4);
        ms.hud_alt = get<float>(p, 8);
        ms.climb = get<float>(p, 12);
        snprintf(f, sizeof(f), ",,,,%.2f,,,,,,%.2f,%.2f,%.2f,,,", ms.hud_alt, ms.airspeed, ms.groundspeed, ms.climb);
        log_line(t, "HUD", f);
        break;
    case ID_GPS_RAW_INT:
        ms.t_gps = t;
        ms.fix = p[28];
        ms.sats = p[29];
        snprintf(f, sizeof(f), ",,,,%.2f,%.7f,%.7f,,,,,,,%d,%d,", get<int32_t>(p, 16) * 1e-3, get<int32_t>(p, 8) * 1e-7,
                 get<int32_t>(p, 12) * 1e-7, ms.fix, ms.sats);
        log_line(t, "GPS", f);
        break;
    case ID_SYSTEM_TIME:
        ms.unix_us = get<uint64_t>(p, 0);
        snprintf(f, sizeof(f), ",,,,,,,,,,,,,,,%llu", (unsigned long long)ms.unix_us);
        log_line(t, "TIME", f);
        break;
    }
    pthread_mutex_unlock(&ms_mtx);
}

void mav_feed(const uint8_t *in, int n)
{
    pthread_mutex_lock(&ms_mtx);
    ms.n_bytes += n;
    pthread_mutex_unlock(&ms_mtx);
    while (n > 0) {
        int k = n < MAV_BUF - buf_n ? n : MAV_BUF - buf_n;
        memcpy(buf + buf_n, in, k);
        buf_n += k; in += k; n -= k;
        // Разбираем, пока в буфере есть целые пакеты.
        int pos = 0;
        for (;;) {
            while (pos < buf_n && buf[pos] != MAV_STX2 && buf[pos] != MAV_STX1) pos++;   // ищем начало пакета
            if (pos >= buf_n) break;
            int v2 = buf[pos] == MAV_STX2, hdr = v2 ? 10 : 6;
            if (buf_n - pos < hdr) break;                       // заголовок ещё не пришёл целиком
            int len = buf[pos + 1];
            int sig = v2 && (buf[pos + 2] & 0x01) ? 13 : 0;     // подписанный пакет
            int total = hdr + len + 2 + sig;
            if (buf_n - pos < total) break;                     // пакет ещё не пришёл целиком
            const uint8_t *q = buf + pos;
            unsigned id = v2 ? (unsigned)q[7] | ((unsigned)q[8] << 8) | ((unsigned)q[9] << 16) : q[5];
            int sysid = v2 ? q[5] : q[3];
            int extra = crc_extra(id);
            // Чужой тип: проверить нечем. Сдвигаемся на байт, а не на «длину пакета»: это может быть ложное начало
            // (байт 0xFD в шуме или в чужих данных) с выдуманной длиной — иначе перескочили бы настоящие пакеты.
            if (extra < 0) { pos++; continue; }
            uint16_t crc = 0xFFFF;
            for (int i = 1; i < hdr + len; i++) crc = crc_acc(crc, q[i]);
            crc = crc_acc(crc, (uint8_t)extra);
            if (crc != (uint16_t)(q[hdr + len] | (q[hdr + len + 1] << 8))) {
                // Не сошлось: это был не пакет (байт 0xFD/0xFE внутри чужих данных) или помеха — сдвиг на байт.
                pthread_mutex_lock(&ms_mtx);
                ms.n_crc_err++;
                pthread_mutex_unlock(&ms_mtx);
                pos++;
                continue;
            }
            uint8_t pl[64] = { 0 };                              // данные, дополненные нулями (v2 режет нули)
            memcpy(pl, q + hdr, len < 64 ? len : 64);
            handle(id, sysid, pl);
            pos += total;
        }
        memmove(buf, buf + pos, buf_n - pos);
        buf_n -= pos;
        if (buf_n >= MAV_BUF) buf_n = 0;                        // мусор без начала пакета — выбросить
    }
}

/**
 * @brief Отправить контроллеру COMMAND_LONG «присылай сообщение id раз в period_us» (MAVLink v2).
 */
static void request_interval(int target, unsigned id, float period_us)
{
    uint8_t p[33] = { 0 };
    float p1 = (float)id;
    uint16_t cmd = CMD_SET_MESSAGE_INTERVAL;
    memcpy(p + 0, &p1, 4);              // param1 — тип сообщения
    memcpy(p + 4, &period_us, 4);       // param2 — период, мкс
    memcpy(p + 28, &cmd, 2);
    p[30] = (uint8_t)target;            // target_system
    p[31] = 1;                          // target_component: автопилот
    uint8_t f[10 + 33 + 2] = { MAV_STX2, 33, 0, 0, tx_seq++, MY_SYSID, MY_COMPID, ID_COMMAND_LONG, 0, 0 };
    memcpy(f + 10, p, 33);
    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 10 + 33; i++) crc = crc_acc(crc, f[i]);
    crc = crc_acc(crc, 152);
    f[43] = crc & 0xFF;
    f[44] = crc >> 8;
    if (write(fd, f, sizeof(f)) < 0) { /* порт только на приём (не подключён TX) — не страшно */ }
}

/**
 * @brief Поток приёма: читает порт, разбирает, при необходимости просит контроллер присылать нужное.
 */
static void *rx_thread(void *arg)
{
    (void)arg;
    uint8_t in[256];
    while (!stop_rx) {
        int n = (int)read(fd, in, sizeof(in));
        if (n > 0) mav_feed(in, n);
        else if (n == 0 && !is_tty) break;          // файл кончился (проверка на ПК)
        if (!is_tty) continue;
        // Контроллер известен, а ATTITUDE нет (или давно не было) — попросить: углы 50 Гц, позиция и HUD 10 Гц,
        // GPS 5 Гц, время раз в секунду. Шлём не чаще REQ_EVERY.
        double t = mono();
        MavState s;
        mav_get(&s);
        if (s.sysid && t - t_req > REQ_EVERY && (s.t_att == 0 || t - s.t_att > ATT_STALE || s.n_att < 3)) {
            request_interval(s.sysid, ID_ATTITUDE, 20000);
            request_interval(s.sysid, ID_GLOBAL_POS, 100000);
            request_interval(s.sysid, ID_VFR_HUD, 100000);
            request_interval(s.sysid, ID_GPS_RAW_INT, 200000);
            request_interval(s.sysid, ID_SYSTEM_TIME, 1000000);
            t_req = t;
        }
    }
    return NULL;
}

/**
 * @brief Скорость в бодах → константа termios (0 — не поддерживается).
 */
static speed_t baud_const(int baud)
{
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1500000: return B1500000;
    default: return 0;
    }
}

int mav_open(const char *dev, int baud)
{
    memset(&ms, 0, sizeof(ms));
    fd = strcmp(dev, "-") ? open(dev, O_RDWR | O_NOCTTY) : 0;
    if (fd < 0) fd = open(dev, O_RDONLY);       // обычный файл только на чтение (проверка на ПК)
    if (fd < 0) { perror(dev); return -1; }
    is_tty = isatty(fd);
    if (is_tty) {
        speed_t sp = baud_const(baud);
        if (!sp) { fprintf(stderr, "mav: unsupported baud %d\n", baud); close(fd); fd = -1; return -1; }
        struct termios tio;
        tcgetattr(fd, &tio);
        cfmakeraw(&tio);                        // байты как есть: без эха, без замен \r\n, 8N1
        cfsetispeed(&tio, sp);
        cfsetospeed(&tio, sp);
        tio.c_cflag |= CLOCAL | CREAD;
        tio.c_cflag &= ~CRTSCTS;                // без аппаратного управления потоком
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 1;                    // read ждёт не дольше 0,1 с — поток успевает заметить «стоп»
        tcsetattr(fd, TCSANOW, &tio);
        tcflush(fd, TCIFLUSH);
    }
    stop_rx = 0;
    if (pthread_create(&rx_tid, NULL, rx_thread, NULL) != 0) { close(fd); fd = -1; return -1; }
    rx_on = 1;
    return 0;
}

void mav_set_log(FILE *f)
{
    pthread_mutex_lock(&ms_mtx);
    log_f = f;
    if (f) fprintf(f, "t,msg,roll_deg,pitch_deg,yaw_deg,alt_rel_m,alt_msl_m,lat,lon,vn,ve,vd,airspeed,groundspeed,climb,"
                      "fix,sats,unix_us\n");
    pthread_mutex_unlock(&ms_mtx);
}

void mav_set_signs(int roll_sign, int pitch_sign)
{
    roll_k = roll_sign < 0 ? -1.0f : 1.0f;
    pitch_k = pitch_sign < 0 ? -1.0f : 1.0f;
}

void mav_signs_from_cfg(const char *cfg_path)
{
    int rs = 1, ps = 1;
    FILE *f = fopen(cfg_path, "r");
    if (f) {
        char line[256];
        while (fgets(line, sizeof(line), f)) {
            // строки вида «-mav-roll-sign -1   # комментарий»; закомментированные (#…) не подходят
            if (!strncmp(line, "-mav-roll-sign", 14)) rs = atoi(line + 14);
            else if (!strncmp(line, "-mav-pitch-sign", 15)) ps = atoi(line + 15);
        }
        fclose(f);
    }
    mav_set_signs(rs, ps);
}

void mav_get(MavState *out)
{
    pthread_mutex_lock(&ms_mtx);
    *out = ms;
    pthread_mutex_unlock(&ms_mtx);
}

void mav_write_live(const char *path, const char *who)
{
    static unsigned seq = 0;
    MavState s;
    mav_get(&s);
    double now = mono();
    // Сколько секунд назад пришло сообщение; -1 — не приходило ни разу.
    double a_att = s.t_att > 0 ? now - s.t_att : -1, a_pos = s.t_pos > 0 ? now - s.t_pos : -1;
    double a_hud = s.t_hud > 0 ? now - s.t_hud : -1;
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f, "who=%s seq=%u age_att=%.2f age_pos=%.2f age_hud=%.2f roll=%.2f pitch=%.2f yaw=%.2f "
               "alt_rel=%.2f alt_msl=%.2f climb=%.2f gs=%.2f fix=%d sats=%d msgs=%u crc_err=%u att=%u bytes=%llu sysid=%d\n",
            who, ++seq, a_att, a_pos, a_hud, s.roll * 57.29578f, s.pitch * 57.29578f, s.yaw * 57.29578f,
            s.alt_rel, s.alt_msl, s.climb, s.groundspeed, s.fix, s.sats, s.n_msgs, s.n_crc_err, s.n_att,
            s.n_bytes, s.sysid);
    fclose(f);
    rename(tmp, path);      // атомарная подмена: веб читает всегда целую строку
}

void mav_close(void)
{
    if (rx_on) {
        stop_rx = 1;
        pthread_join(rx_tid, NULL);
        rx_on = 0;
    }
    if (fd > 0) close(fd);
    fd = -1;
    pthread_mutex_lock(&ms_mtx);
    if (log_f) { fflush(log_f); fsync(fileno(log_f)); }
    log_f = NULL;
    pthread_mutex_unlock(&ms_mtx);
}
