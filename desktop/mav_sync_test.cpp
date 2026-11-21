/** @file mav_sync_test.cpp
 * @brief Проверка TIMESYNC на ПК: фильтр и настоящий поток MAVLink через псевдо-UART.
 * Запуск: desktop/build/mav_sync_test. Плата не нужна.
 */
#include "mavlink_rx.h"
#include "time_sync.h"
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>
#include <time.h>
#include <vector>

/** @brief Завершить проверку при нарушении условия. @param ok условие @param msg описание. */
static void check(bool ok,const char *msg) { if (!ok) { fprintf(stderr,"FAIL %s\n",msg); exit(1); } }
/** @brief Часы теста, с. @return CLOCK_MONOTONIC. */
static double now() { timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec+t.tv_nsec*1e-9; }
/** @brief CRC MAVLink. @param c CRC @param b байт @return обновлённый CRC. */
static uint16_t crc(uint16_t c,uint8_t b) { uint8_t t=b^(uint8_t)c; t^=t<<4; return (c>>8)^((uint16_t)t<<8)^((uint16_t)t<<3)^(t>>4); }
/** @brief Послать пакет имитатора. @param fd UART @param id тип @param extra CRC_EXTRA @param p payload @param n длина @param comp компонент. */
static void send_packet(int fd,int id,int extra,const void *p,int n,int comp=1)
{
    uint8_t f[100]={253,(uint8_t)n,0,0,0,1,(uint8_t)comp,(uint8_t)id,0,0};
    memcpy(f+10,p,n); uint16_t c=65535;
    for(int i=1;i<n+10;++i) c=crc(c,f[i]); c=crc(c,extra);
    f[n+10]=c; f[n+11]=c>>8;
    check(write(fd,f,n+12)==n+12,"UART write");
}
/** @brief Проверить фильтр и обмен через UART. @return код проверки. */
int main()
{
    TimeSync s={}; double off=0,rtt=0;
    check(!time_sync_estimate(s,1,off,rtt),"initial invalid");
    for(int i=1;i<=3;++i) { s.pending=(int64_t)i*1000000000; check(time_sync_reply(s,s.pending,(int64_t)((i+10.005)*1e9),i+.01),"reply"); }
    check(time_sync_estimate(s,3.02,off,rtt)&&fabs(off-10)<1e-6,"offset sign");
    check(!time_sync_reply(s,3000000000LL,1,3.03),"duplicate");
    check(!time_sync_estimate(s,9,off,rtt),"stale");
    s.pending=10000000000LL;
    check(!time_sync_reply(s,s.pending,20000000000LL,10.2),"high RTT");
    s.pending=11000000000LL;
    check(!time_sync_reply(s,s.pending+1,21000000000LL,11.01),"foreign echo");
    check(time_sync_reply(s,s.pending,1000000000LL,11.01),"reboot reply");
    check(s.epoch==1&&!time_sync_estimate(s,11.02,off,rtt),"reboot invalidates");

    int fd=posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK);
    check(fd>=0&&grantpt(fd)==0&&unlockpt(fd)==0,"PTY open");
    check(mav_open(ptsname(fd),115200)==0,"receiver open");
    FILE *log=tmpfile(); check(log!=NULL,"log"); mav_set_log(log);
    std::vector<uint8_t> bytes;
    double begin=now(), last=0; MavState state={};
    while(now()-begin<6 && !state.sync_valid) {
        double t=now();
        if(t-last>.02) {
            uint8_t hb[9]={}; hb[4]=1; hb[5]=3; send_packet(fd,0,50,hb,9);
            uint8_t att[28]={}; uint32_t boot=(uint32_t)((t+10)*1000); memcpy(att,&boot,4);
            float roll=.25f; memcpy(att+4,&roll,4); send_packet(fd,30,39,att,28);
            uint8_t pos[28]={}; memcpy(pos,&boot,4); send_packet(fd,33,104,pos,28);
            last=t;
        }
        uint8_t data[256]; int n=read(fd,data,sizeof(data));
        if(n>0) bytes.insert(bytes.end(),data,data+n);
        while(bytes.size()>=12) {
            if(bytes[0]!=253) { bytes.erase(bytes.begin()); continue; }
            size_t len=bytes[1]+12; if(bytes.size()<len) break;
            if(bytes[7]==111) {
                int64_t payload[2]={(int64_t)((now()+10)*1e9),0};
                memcpy(&payload[1],bytes.data()+18,8);
                send_packet(fd,111,34,payload,16,42); // чужой компонент не меняет часы
                send_packet(fd,111,34,payload,16);
            }
            bytes.erase(bytes.begin(),bytes.begin()+len);
        }
        usleep(1000); mav_get(&state);
    }
    check(state.sync_valid,"real UART sync");
    check(fabs(state.sync_offset-10)<.02 && state.sync_rtt<.1,"UART clock offset");
    check(state.att_boot_ms && state.pos_boot_ms && fabs(state.roll-.25)<1e-6,"source stamps");
    MavState matched={}; double capture=now()-.05;
    mav_get_frame(&matched,capture);
    check(matched.sync_valid && matched.att_alignment==2,"capture interpolation");
    check(fabs(matched.att_used_boot_s-capture-matched.sync_offset)<1e-6,"capture timestamp");
    mav_get_frame(&matched,now()-20);
    check(matched.att_alignment==3 && matched.t_att==0,"no data for old frame");
    mav_close(); rewind(log); char line[1024]; check(fgets(line,sizeof(line),log)&&strstr(line,"source_us"),"CSV header");
    bool got_sync=false; while(fgets(line,sizeof(line),log)) if(strstr(line,",SYNC,")) got_sync=true;
    check(got_sync,"sync audit log"); fclose(log); close(fd);
    printf("PASS: offset, stale, RTT, reboot, foreign echo/component, UART, source stamps, CSV\n");
    return 0;
}
