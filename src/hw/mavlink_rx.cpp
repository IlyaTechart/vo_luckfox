/**
 * @file mavlink_rx.cpp
 * @brief Приём MAVLink с полётного контроллера по UART (см. mavlink_rx.h): цикл чтения, разбор пакетов,
 *        журнал mav.csv, запрос нужных сообщений у контроллера.
 *
 * Пакет MAVLink v2: 0xFD, длина, флаги ×2, номер, система, компонент, тип (3 байта), данные, CRC (2 байта)
 * [+13 байт подписи, если флаг 0x01]. v1: 0xFE, длина, номер, система, компонент, тип (1 байт), данные, CRC.
 * CRC — CRC-16/X.25 по всему после стартового байта и ещё по одному байту CRC_EXTRA, своему для каждого типа
 * (он «запечатывает» раскладку полей: старая/чужая версия сообщения не пройдёт проверку). В v2 нули в конце
 * данных отрезаются — перед разбором данные дополняются нулями до полной длины.
 * Числа в пакете — little-endian, как и у процессора платы и ПК, поэтому поля читаются memcpy по смещению.
 */
#include "../record/flight_codec.h"
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <time.h>
#include <math.h>
#include <poll.h>
#include <errno.h>
#include <initializer_list>
#include <sys/file.h>
#include <sys/stat.h>
#include "mavlink_rx.h"
#include "time_sync.h"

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
#define ID_SCALED_IMU   26 ///< Основной IMU автопилота.
#define ID_SCALED_PRESSURE 29 ///< Давление первого барометра, гПа.
#define ID_ATTITUDE     30
#define ID_GLOBAL_POS   33
#define ID_VFR_HUD      74
#define ID_COMMAND_LONG 76
#define ID_TIMESYNC 111 ///< обмен часами, CRC_EXTRA 34
#define ID_EKF_STATUS 193 ///< EKF_STATUS_REPORT из ardupilotmega.xml.
#define ID_EXTENDED_SYS_STATE 245 ///< Статус посадки по решению автопилота.
#define CMD_SET_MESSAGE_INTERVAL 511    ///< MAV_CMD_SET_MESSAGE_INTERVAL: param1 — тип, param2 — период, мкс

static FcTelemetry        ms;                  ///< состояние в потоке-владельце UART
static FILE *imu_f; ///< Отдельный журнал акселерометра и гироскопа.
static double imu_request; ///< Последний запрос SCALED_IMU.
static bool want_imu; ///< Запрашивать сырые данные IMU для записи.
static bool want_ekf; ///< Запрашивать статус только для выхода ODOMETRY.
static double ekf_request; ///< Время последнего запроса статуса EKF на Zero.
static bool want_delta; ///< Запрашивать давление и статус посадки только для приращений.
static double baro_request; ///< Время последнего запроса давления, с.
static double ground_request, last_state, ground_since; ///< Запрос, ответ и начало непрерывной стоянки, с.
static constexpr double state_timeout=.3; ///< До трёх периодов статуса на частоте 10 Гц.
static double disarmed_since; ///< Начало непрерывных HEARTBEAT без флага арминга, с.
static constexpr double heartbeat_timeout=1.5; ///< Возраст подтверждения разоружения при частоте 1 Гц, с.
static FILE *gps_f; ///< Трек GPS_RAW_INT с навигационным решением.
static void (*on_sample)(const FcTelemetry &,double); ///< Получатель проверенных измерений.
static FILE           *log_f = NULL;        ///< журнал mav.csv или NULL
static float           roll_k = 1.0f;       ///< знак крена (mav_set_signs, ключ -mav-roll-sign)
static float           pitch_k = 1.0f;      ///< знак тангажа (ключ -mav-pitch-sign)
static bool log_dirty; ///< После последнего сброса в CSV появились данные.
static double          log_sync = 0;        ///< когда журнал последний раз сбрасывался на диск
static int             fd = -1;             ///< порт
static int             is_tty = 0;          ///< 1 — настоящий последовательный порт (можно писать запросы)
static unsigned char   buf[MAV_BUF];        ///< ещё не разобранные байты
static int             buf_n = 0;           ///< сколько их
static unsigned char   tx_seq = 0;          ///< номер нашего пакета
static TimeSync clock_sync = {}; ///< оценка часов контроллера
static double t_timesync = 0; ///< последний запрос часов
static double          t_req = 0;           ///< когда последний раз слали запросы
static double last_heartbeat; ///< Время сообщения именно от выбранного автопилота.
static struct {
    uint8_t bytes[245]; ///< Оставшаяся часть одного MAVLink 2, без подписи.
    size_t begin, end; ///< Смещения начала и конца остатка.
    bool odometry; ///< Пакет учитывается в счётчиках одометрии.
    uint8_t seq; ///< Независимая нумерация компонента VO.
    uint64_t last_us; ///< Защита от повтора экспозиции.
    unsigned sent, dropped; ///< Полностью отданы UART и отброшены до передачи.
    unsigned ground_accepted; ///< Нулевые пакеты стоянки, принятые на передачу UART.
    unsigned message_id; ///< Тип последнего поставленного на передачу измерения.
    double max_age_ms; ///< Наибольший возраст при передаче в драйвер.
} tx; ///< Состояние неблокирующей записи, один владелец.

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
    case ID_SCALED_IMU:   return 170;
    case ID_SCALED_PRESSURE: return 115;
    case ID_ATTITUDE:     return 39;
    case ID_GLOBAL_POS:   return 104;
    case ID_VFR_HUD:      return 20;
    case ID_COMMAND_LONG: return 152;
    case ID_TIMESYNC: return 34;
    case ID_EKF_STATUS: return 71;
    case ID_EXTENDED_SYS_STATE: return 130;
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

/** @brief Обновить качество привязки; UTC-ответы не выдаём за часы от загрузки. @param t время платы. */
static void update_sync(double t)
{
    ms.sync_valid = time_sync_estimate(clock_sync, t, ms.sync_offset, ms.sync_rtt);
    if (ms.sync_epoch!=clock_sync.epoch) ms.t_baro=ms.t_ekf=last_state=ground_since=disarmed_since=0;
    ms.sync_epoch = clock_sync.epoch;
    // Проверяем домен по независимой исходной метке ATTITUDE. Без неё boot-привязка неизвестна.
    if (!ms.t_att || t-ms.t_att > 2. ||
        !(fabs(ms.t_att + ms.sync_offset - ms.att_boot_ms*.001) <= 2.)) ms.sync_valid = 0;
}

/**
 * @brief Записать строку журнала. Пустые поля — у сообщений, где этих величин нет.
 */
static void log_line(double t, const char *msg, const char *fields, int field_size, uint64_t source_us=0,
                     const char *domain="", int64_t tc1=0, int64_t ts1=0)
{
    if (!log_f && !gps_f) return;
    update_sync(t);
    if (log_f) {
        LOG_ROW(log_f,Mav,t,msg);
        if (field_size >= 0 && field_size < 256) fwrite(fields,1,field_size,log_f);
        else if (fileno(log_f) < 0) fputs("\377\376", log_f);
        LOG_ROW(log_f,MavEnd,
            (unsigned long long)source_us, domain, ms.sync_valid, ms.sync_offset, ms.sync_rtt,
            ms.sync_epoch, (long long)tc1, (long long)ts1);
    }
    log_dirty=true;
}

/** @brief Сбрасывает накопленные CSV по таймеру, включая паузу в потоке UART. @param final Подтвердить запись при закрытии. */
static void flush_logs(bool final)
{
    if (!log_dirty && !final) return;
    bool sync_files = final || !getenv("VO_RECORD_GROUP_SYNC");
    if (log_f) { fflush(log_f); if (sync_files && fileno(log_f)>=0) fsync(fileno(log_f)); }
    if (gps_f) { fflush(gps_f); if (sync_files && fileno(gps_f)>=0) fsync(fileno(gps_f)); }
    if (imu_f) { fflush(imu_f); if (sync_files && fileno(imu_f)>=0) fsync(fileno(imu_f)); }
    log_dirty=false;
}

/**
 * @brief Обработать проверенный пакет: обновить состояние и журнал.
 * @param id     тип сообщения
 * @param sysid  номер системы отправителя
 * @param compid компонент отправителя
 * @param p      данные, дополненные нулями до 64 байт
 */
static void handle(unsigned id, int sysid, int compid, const uint8_t *p)
{
    double t = mono();
    char f[256];
    ms.n_msgs++;
    if (id != ID_HEARTBEAT && (!ms.sysid || sysid != ms.sysid || compid != ms.compid)) {
        return;
    }
    int length;
    switch (id) {
    case ID_HEARTBEAT: {
        int type = p[4], autopilot = p[5];
        // Контроллер — не наземная станция (тип 6) и не «нет автопилота» (8).
        if (!ms.sysid && type != 6 && autopilot != 8) { ms.sysid = sysid; ms.compid = compid; }
        if (sysid==ms.sysid && compid==ms.compid) {
            // Только штатный STANDBY. При арминге или потере статуса закрываем допуск сразу.
            if ((p[6]&128) || p[7]!=3) disarmed_since=0;
            else if (!disarmed_since || t-last_heartbeat>heartbeat_timeout) disarmed_since=t;
            last_heartbeat=t;
        }
        break;
    }
    case ID_EXTENDED_SYS_STATE:
        // Только MAV_LANDED_STATE_ON_GROUND. TAKEOFF, LANDING и неизвестный статус запрещают нули.
        if (p[1]!=1) ground_since=0;
        else if (!ground_since || t-last_state>state_timeout) ground_since=t;
        last_state=t;
        break;
    case ID_EKF_STATUS:
        ms.ekf_flags=get<uint16_t>(p,20);
        ms.t_ekf=t;
        break;
    case ID_SCALED_PRESSURE: {
        const uint32_t boot=get<uint32_t>(p,0);
        const float pressure=get<float>(p,4);
        // Дубликат не должен продлевать срок годности старого давления.
        if (!want_delta || !boot || (ms.t_baro && boot<=ms.baro_ms) ||
            !(pressure>=200 && pressure<=1200)) return;
        ms.baro_ms=boot;
        ms.pressure_hpa=pressure;
        ms.t_baro=t;
        break;
    }
    case ID_SCALED_IMU:
        if (!want_imu) return;
        ms.imu_ms = get<uint32_t>(p,0);
        ms.t_imu = t;
        for (int i=0; i<3; ++i) {
            ms.acc[i] = get<int16_t>(p,4+2*i)*0.00980665f;
            ms.gyro[i] = get<int16_t>(p,10+2*i)*0.001f;
        }
        if (imu_f) {
            LOG_ROW(imu_f,Imu,t,ms.imu_ms,
                    clock_sync.epoch,ms.acc[0],ms.acc[1],ms.acc[2],ms.gyro[0],ms.gyro[1],ms.gyro[2]);
            log_dirty=true;
        }
        break;
    case ID_ATTITUDE:
        // Плохой пакет не должен обновить ни возраст позы, ни эпоху синхронизации.
        if (!isfinite(get<float>(p,4)) || !isfinite(get<float>(p,8)) || !isfinite(get<float>(p,12))) return;
        if (ms.t_att && get<uint32_t>(p,0) + 1000ULL < ms.att_boot_ms) {
            unsigned epoch=clock_sync.epoch+1;
            clock_sync=TimeSync{}; clock_sync.epoch=epoch;

            ms.t_imu=ms.t_pos=ms.t_hud=ms.t_gps=0; // данные до перезагрузки не относятся к новому полёту
        }
        ms.att_boot_ms = get<uint32_t>(p,0);
        ms.t_att = t;
        ms.roll = roll_k * get<float>(p, 4);       // знак — по настройке: контроллер может стоять повёрнутым
        ms.pitch = pitch_k * get<float>(p, 8);
        ms.yaw = get<float>(p, 12);
        ms.n_att++;
        length = LOG_PACK(f,Att,ms.roll * 180 / M_PI, ms.pitch * 180 / M_PI,
                 ms.yaw * 180 / M_PI);
        log_line(t, "ATT", f,length, (uint64_t)ms.att_boot_ms*1000, "boot");
        break;
    case ID_GLOBAL_POS:
        ms.pos_boot_ms = get<uint32_t>(p,0);
        ms.t_pos = t;
        ms.lat = get<int32_t>(p, 4) * 1e-7;
        ms.lon = get<int32_t>(p, 8) * 1e-7;
        ms.alt_msl = get<int32_t>(p, 12) * 1e-3f;
        ms.alt_rel = get<int32_t>(p, 16) * 1e-3f;
        ms.vn = get<int16_t>(p, 20) * 0.01f;
        ms.ve = get<int16_t>(p, 22) * 0.01f;
        ms.vd = get<int16_t>(p, 24) * 0.01f;
        length = LOG_PACK(f,Pos,ms.alt_rel, ms.alt_msl, ms.lat, ms.lon,
                 ms.vn, ms.ve, ms.vd);
        log_line(t, "POS", f,length, (uint64_t)ms.pos_boot_ms*1000, "boot");
        break;
    case ID_VFR_HUD:
        for (int i=0; i<16; i+=4) if (!isfinite(get<float>(p,i))) return;
        ms.t_hud = t;
        ms.airspeed = get<float>(p, 0);
        ms.groundspeed = get<float>(p, 4);
        ms.hud_alt = get<float>(p, 8);
        ms.climb = get<float>(p, 12);
        length = LOG_PACK(f,Hud,ms.hud_alt, ms.airspeed, ms.groundspeed, ms.climb);
        log_line(t, "HUD", f,length);
        break;
    case ID_GPS_RAW_INT:
        ms.gps_time_us = get<uint64_t>(p,0);
        ms.t_gps = t;
        ms.fix = p[28];
        ms.sats = p[29];
        length = LOG_PACK(f,Fix,get<int32_t>(p, 16) * 1e-3, get<int32_t>(p, 8) * 1e-7,
                 get<int32_t>(p, 12) * 1e-7, ms.fix, ms.sats);
        if (gps_f && ms.fix >= 2) {
            LOG_ROW(gps_f,Gps,t,
                    (unsigned long long)ms.gps_time_us,ms.gps_time_us>100000000000000ULL?"utc":"boot",
                    get<int32_t>(p,8)*1e-7,get<int32_t>(p,12)*1e-7,get<int32_t>(p,16)*.001,ms.fix,ms.sats);
        }
        log_line(t, "GPS", f,length, ms.gps_time_us, ms.gps_time_us>100000000000000ULL?"utc":"boot");
        break;
    case ID_SYSTEM_TIME:
        ms.system_boot_ms = get<uint32_t>(p,8);
        ms.unix_us = get<uint64_t>(p, 0);
        length = LOG_PACK(f,Time,(unsigned long long)ms.unix_us);
        log_line(t, "TIME", f,length, (uint64_t)ms.system_boot_ms*1000, "boot");
        break;
    case ID_TIMESYNC: {
        int64_t tc1=get<int64_t>(p,0), ts1=get<int64_t>(p,8);
        // Расширенные адреса могут отсутствовать у старых автопилотов; echo обязателен всегда.
        if ((p[16] && p[16]!=MY_SYSID) || (p[17] && p[17]!=MY_COMPID)) break;
        unsigned before=clock_sync.epoch;
        int accepted=time_sync_reply(clock_sync,ts1,tc1,t);
        if (before!=clock_sync.epoch) ms.t_att=ms.t_imu=ms.t_pos=ms.t_hud=ms.t_gps=0;
        log_line(t, accepted?"SYNC":"SYNC_REJECT", ",,,,,,,,,,,,,,,", 15, 0, "", tc1, ts1);
        }
        break;
    }
    if (on_sample) { update_sync(t); on_sample(ms,t); }
}

void mav_feed(const uint8_t *in, int n)
{
    ms.n_bytes += n;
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
                ms.n_crc_err++;
                pos++;
                continue;
            }
            uint8_t pl[64] = { 0 };                              // данные, дополненные нулями (v2 режет нули)
            memcpy(pl, q + hdr, len < 64 ? len : 64);
            handle(id, sysid, v2?q[6]:q[4], pl);
            pos += total;
        }
        memmove(buf, buf + pos, buf_n - pos);
        buf_n -= pos;
        if (buf_n >= MAV_BUF) buf_n = 0;                        // мусор без начала пакета — выбросить
    }
}

/** @brief Дописать хвост без ожидания. Пока хвост занят, новый кадр не вклеивается внутрь.
 * @return true при завершении записи. */
static bool flush_tx()
{
    if (tx.begin==tx.end) return true;
    const ssize_t n=write(fd,tx.bytes+tx.begin,tx.end-tx.begin);
    if (n>0) tx.begin+=n;
    else if (n<0 && errno!=EINTR && errno!=EAGAIN && errno!=EWOULDBLOCK) {
        if (tx.odometry) ++tx.dropped;
        tx.begin=tx.end=0;
        return false;
    }
    if (tx.begin!=tx.end) return false;
    if (tx.odometry) ++tx.sent;
    return true;
}

/** @brief Передать один пакет. При переполнении сохраняем только уже начатую запись.
 * @param data Байты пакета. @param size Размер. @param odom Это ODOMETRY.
 * @return true, если запись началась. */
static bool send_frame(const uint8_t *data,size_t size,bool odom=false)
{
    if (size>sizeof(tx.bytes) || !flush_tx()) return false;
    const ssize_t n=write(fd,data,size);
    if (n<=0) return false;
    tx.odometry=odom;
    tx.begin=0;
    tx.end=size-(size_t)n;
    if (tx.end) memcpy(tx.bytes,data+n,tx.end);
    else if (odom) ++tx.sent;
    return true;
}

bool mav_send_odometry(const OdometryPacket &p)
{
    const double now=mono();
    const uint64_t us=(uint64_t)(now*1e6);
    double norm=0;
    for (float v:p.q) norm+=v*v;
    bool finite=true;
    for (int i=0;i<3;++i) finite=finite && isfinite(p.xyz[i]) && isfinite(p.velocity[i]);
    update_sync(now);
    if (!is_tty || !ms.sysid || !last_heartbeat || now-last_heartbeat>3 ||
        !ms.sync_valid || p.epoch!=ms.sync_epoch || p.version!=ODOM_VERSION ||
        p.us<=tx.last_us || p.us>us || us-p.us>ODOM_MAX_US ||
        !finite || !(fabs(norm-1)<.001)) {
        ++tx.dropped;
        return false;
    }
    // common.xml, ID 331. quality=0 (оценка качества неизвестна), последний нуль
    // убирается по правилам MAVLink 2. Компонент 197 принадлежит VO, sysid берём у борта.
    constexpr int length=232;
    uint8_t f[10+length+2]={MAV_STX2,length,0,0,tx.seq,(uint8_t)ms.sysid,197,75,1,0};
    uint8_t *b=f+10;
    memcpy(b,&p.us,8);
    memcpy(b+8,p.xyz,12);
    memcpy(b+20,p.q,16);
    memcpy(b+36,p.velocity,12);
    // Угловые скорости на экспозиции и ковариации не оценены. Не объявляем нулевую дисперсию.
    const float unknown=NAN;
    for (int offset:{48,52,56,60,144}) memcpy(b+offset,&unknown,4);
    b[228]=20; // MAV_FRAME_LOCAL_FRD
    b[229]=12; // MAV_FRAME_BODY_FRD
    b[230]=p.reset;
    b[231]=2;  // MAV_ESTIMATOR_TYPE_VISION
    uint16_t crc=0xffff;
    for (int i=1;i<10+length;++i) crc=crc_acc(crc,f[i]);
    crc=crc_acc(crc,91);
    memcpy(b+length,&crc,2);
    if (!send_frame(f,sizeof(f),true)) { ++tx.dropped; return false; }
    tx.message_id=331;
    ++tx.seq;
    tx.last_us=p.us;
    tx.max_age_ms=fmax(tx.max_age_ms,(us-p.us)*.001);
    return true;
}

bool mav_send_delta(const VisionDeltaPacket &p)
{
    constexpr unsigned id=11011, length=44;
    const double now=mono();
    const uint64_t us=(uint64_t)(now*1e6);
    update_sync(now);
    bool finite=true, stationary=true;
    for (int i=0;i<3;++i) {
        finite=finite && isfinite(p.angle[i]) && isfinite(p.position[i]);
        stationary=stationary && p.angle[i]==0 && p.position[i]==0;
    }
    // Проверяем последний ответ прямо перед UART, включая время ожидания в сокете.
    const bool disarmed=p.version==DISARMED_GROUND_VERSION && disarmed_since>0 &&
        now-last_heartbeat<=heartbeat_timeout && p.us>=p.dt_us && (p.us-p.dt_us)*1e-6>=disarmed_since;
    const bool ground=(p.version==GROUND_VERSION || disarmed) && stationary && want_delta && ground_since>0 &&
        now-last_state<=state_timeout && p.us>=p.dt_us && (p.us-p.dt_us)*1e-6>=ground_since;
    if (!is_tty || !ms.sysid || !last_heartbeat || now-last_heartbeat>3 ||
        !ms.sync_valid || p.epoch!=ms.sync_epoch || (p.version!=DELTA_VERSION && !ground) ||
        p.us>us || us-p.us>ODOM_MAX_US || !p.dt_us || p.dt_us>DELTA_MAX_US ||
        p.dt_us>p.us || p.us-p.dt_us<tx.last_us || !finite ||
        !(p.confidence>0 && p.confidence<=100)) {
        ++tx.dropped;
        return false;
    }
    // ardupilotmega.xml, little-endian. Время и длительность относятся к экспозициям.
    uint8_t f[10+length+2]={MAV_STX2,length,0,0,tx.seq,(uint8_t)ms.sysid,197,id&255,id>>8,0};
    uint8_t *b=f+10;
    memcpy(b,&p.us,8);
    memcpy(b+8,&p.dt_us,8);
    memcpy(b+16,p.angle,12);
    memcpy(b+28,p.position,12);
    memcpy(b+40,&p.confidence,4);
    unsigned len=length;
    while (len>1 && !b[len-1]) --len;
    f[1]=len;
    uint16_t crc=0xffff;
    for (unsigned i=1;i<10+len;++i) crc=crc_acc(crc,f[i]);
    crc=crc_acc(crc,106);
    memcpy(b+len,&crc,2);
    if (!send_frame(f,12+len,true)) { ++tx.dropped; return false; }
    if (ground) ++tx.ground_accepted;
    tx.message_id=id;
    ++tx.seq;
    tx.last_us=p.us;
    tx.max_age_ms=fmax(tx.max_age_ms,(us-p.us)*.001);
    return true;
}

/** @brief Запросить период сообщения. @param target Система. @param id Номер. @param period_us Период, мкс. */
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
    send_frame(f,sizeof(f));
}

/** @brief Запросить часы выбранного автопилота, независимо от потока ATTITUDE. @param s адресат. */
static void request_timesync(const FcTelemetry &s)
{
    uint8_t f[30]={MAV_STX2,18,0,0,tx_seq++,MY_SYSID,MY_COMPID,ID_TIMESYNC,0,0};
    int64_t stamp=(int64_t)(mono()*1e9);
    memcpy(f+18,&stamp,8);
    f[26]=(uint8_t)s.sysid; f[27]=(uint8_t)s.compid;
    uint16_t crc=0xFFFF;
    for (int i=1;i<28;++i) crc=crc_acc(crc,f[i]);
    crc=crc_acc(crc,34); f[28]=crc&255; f[29]=crc>>8;
    clock_sync.pending=stamp;
    // Неполная запись не считается отправленным запросом.
    if (!send_frame(f,sizeof(f))) {
        clock_sync.pending=0;
    }
}

int mav_poll(int timeout_ms,int wake_fd)
{
    pollfd ports[]={{fd,POLLIN,0},{wake_fd,POLLIN,0}};
    auto &port=ports[0];
    if (tx.begin!=tx.end) port.events|=POLLOUT;
    int ready = poll(ports,2,timeout_ms);
    if (ready < 0) return errno == EINTR ? 0 : -1;
    if (port.revents & POLLOUT) flush_tx();
    if (port.revents & POLLIN) {
        uint8_t in[512];
        ssize_t n = read(fd,in,sizeof(in));
        if (n > 0) mav_feed(in,(int)n);
        else if (n == 0 || (errno != EINTR && errno != EAGAIN)) return -1;
    }
    if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;
    double t = mono();
    if (log_dirty && t-log_sync>=1.) {
        flush_logs(false);
        log_sync=t;
    }
    if (is_tty) {
        // Контроллер известен, а ATTITUDE нет (или давно не было) — попросить: углы 50 Гц, позиция и HUD 10 Гц,
        // GPS 5 Гц, время раз в секунду. Шлём не чаще REQ_EVERY.
        FcTelemetry s;
        mav_get(&s);
        if (want_delta && s.sysid && t-baro_request>REQ_EVERY &&
            (!baro_request || t-s.t_baro>.2)) {
            request_interval(s.sysid,ID_SCALED_PRESSURE,40000);
            baro_request=t;
        }
        if (want_delta && s.sysid && t-ground_request>REQ_EVERY &&
            (!ground_request || t-last_state>state_timeout)) {
            request_interval(s.sysid,ID_EXTENDED_SYS_STATE,100000);
            ground_request=t;
        }
        if (want_ekf && s.sysid && t-ekf_request>REQ_EVERY &&
            (!ekf_request || t-s.t_ekf>1.5)) {
            request_interval(s.sysid,ID_EKF_STATUS,500000);
            ekf_request=t;
        }
        if (want_imu && s.sysid && t-imu_request>REQ_EVERY &&
            (!imu_request || t-s.t_imu>.2)) {
            request_interval(s.sysid,ID_SCALED_IMU,40000);
            imu_request=t;
        }
        if (s.sysid && t-t_timesync>=1.) { request_timesync(s); t_timesync=t; }
        if (s.sysid && t - t_req > REQ_EVERY && (s.t_att == 0 || t - s.t_att > ATT_STALE || s.n_att < 3)) {
            request_interval(s.sysid, ID_ATTITUDE, 20000);
            request_interval(s.sysid, ID_GLOBAL_POS, 100000);
            request_interval(s.sysid, ID_VFR_HUD, 100000);
            request_interval(s.sysid, ID_GPS_RAW_INT, 200000);
            request_interval(s.sysid, ID_SYSTEM_TIME, 1000000);
            t_req = t;
        }
    }
    return 0;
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

int mav_open(const char *dev, int baud,unsigned epoch)
{
    tx={};
    last_heartbeat=disarmed_since=0;
    want_imu=getenv("VO_RECORD_IMU")!=nullptr;
    want_ekf=getenv("VO_ODOMETRY_EKF")!=nullptr;
    want_delta=getenv("VO_BODY_DELTA")!=nullptr;
    baro_request=ground_request=last_state=ground_since=0;
    ekf_request=0;
    imu_request=0;
    memset(&ms, 0, sizeof(ms));
    clock_sync=TimeSync{}; clock_sync.epoch=epoch; buf_n=0; t_req=t_timesync=log_sync=0;
    fd = strcmp(dev, "-") ? open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK) : 0;
    if (fd < 0) fd = open(dev, O_RDONLY | O_NOCTTY | O_NONBLOCK);       // порт только на приём или файл для проверки
    if (fd < 0) { perror(dev); return -1; }
    is_tty = isatty(fd);
    if (is_tty) {
        if (flock(fd,LOCK_EX | LOCK_NB)) { perror("mav: UART lock"); close(fd); fd=-1; return -1; }
        speed_t sp = baud_const(baud);
        if (!sp) { fprintf(stderr, "mav: unsupported baud %d\n", baud); close(fd); fd = -1; return -1; }
        struct termios tio;
        if (tcgetattr(fd,&tio)) { perror("tcgetattr"); close(fd); fd=-1; return -1; }
        cfmakeraw(&tio);                        // байты как есть: без эха, без замен \r\n, 8N1
        cfsetispeed(&tio, sp);
        cfsetospeed(&tio, sp);
        tio.c_cflag |= CLOCAL | CREAD;
        tio.c_cflag &= ~CRTSCTS;                // без аппаратного управления потоком
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 1;                    // read ждёт не дольше 0,1 с — поток успевает заметить «стоп»
        if (tcsetattr(fd,TCSANOW,&tio)) { perror("tcsetattr"); close(fd); fd=-1; return -1; }
        tcflush(fd, TCIFLUSH);
    }
    return 0;
}

/** @brief Нужно ли добавить заголовок CSV в открытый файл.
 * @param[in] f Поток журнала или NULL. @return Истина для пустого файла.
 */
static bool needs_header(FILE *f)
{
    struct stat st;
    // При IPC каждая служба присылает заголовок. Повтор отсекает получатель.
    return f && (fileno(f)<0 || (!fstat(fileno(f),&st) && st.st_size==0));
}

void mav_set_log(FILE *f)
{
    log_f = f;
    if (!needs_header(f)) return;
    log_dirty=true;
    fprintf(f, "t,msg,roll_deg,pitch_deg,yaw_deg,alt_rel_m,alt_msl_m,lat,lon,vn,ve,vd,airspeed,groundspeed,climb,"
                      "fix,sats,unix_us,source_us,source_clock,sync_valid,sync_offset_s,sync_rtt_s,sync_epoch,tc1_ns,ts1_ns\n");
}

void mav_on_sample(void (*callback)(const FcTelemetry &,double))
{
    on_sample=callback;
}

void mav_set_imu_log(FILE *f)
{
    imu_f=f;
    if (f && (fileno(f)<0 || ftell(f)==0))
        fputs("receive_s,boot_ms,epoch,ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s\n",f);
}

void mav_set_gps_log(FILE *f)
{
    gps_f=f;
    if (!needs_header(f)) return;
    log_dirty=true;
    fputs("t,source_us,source_clock,lat,lon,alt_msl_m,fix,sats\n",f);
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

void mav_get(FcTelemetry *out)
{
    update_sync(mono());
    *out = ms;
}

void mav_write_live(const char *path, const char *who)
{
    static unsigned seq = 0;
    FcTelemetry s;
    mav_get(&s);
    double now = mono();
    // Сколько секунд назад пришло сообщение; -1 — не приходило ни разу.
    double a_att = s.t_att > 0 ? now - s.t_att : -1, a_pos = s.t_pos > 0 ? now - s.t_pos : -1;
    double a_hud = s.t_hud > 0 ? now - s.t_hud : -1;
    char tmp[128];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    fprintf(f, "who=%s seq=%u odom_tx=%u odom_drop=%u odom_max_ms=%.1f age_att=%.2f age_pos=%.2f age_hud=%.2f roll=%.2f pitch=%.2f yaw=%.2f "
               "alt_rel=%.2f alt_msl=%.2f climb=%.2f gs=%.2f fix=%d sats=%d msgs=%u crc_err=%u att=%u bytes=%llu sysid=%d sync_valid=%d sync_rtt_ms=%.3f sync_offset_s=%.9f sync_epoch=%u ekf_flags=%u age_ekf=%.2f odom_id=%u ground_accepted=%u "
               "pressure_hpa=%.3f age_baro=%.3f\n",
            who, ++seq, tx.sent, tx.dropped, tx.max_age_ms, a_att, a_pos, a_hud, s.roll * 57.29578f, s.pitch * 57.29578f, s.yaw * 57.29578f,
            s.alt_rel, s.alt_msl, s.climb, s.groundspeed, s.fix, s.sats, s.n_msgs, s.n_crc_err, s.n_att,
            s.n_bytes, s.sysid, s.sync_valid, s.sync_rtt*1000, s.sync_offset, s.sync_epoch,
            (unsigned)s.ekf_flags,s.t_ekf>0 ? now-s.t_ekf : -1.,tx.message_id,tx.ground_accepted,
            s.pressure_hpa,s.t_baro>0 ? now-s.t_baro : -1.);
    fclose(f);
    rename(tmp, path);      // атомарная подмена: веб читает всегда целую строку
}

void mav_close(void)
{
    flush_logs(true);
    if (fd > 0) close(fd);
    fd = -1;
    imu_f = gps_f = log_f = NULL;
    on_sample=NULL;
}
