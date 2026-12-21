/** @file mav_sync_test.cpp
 * @brief Проверка TIMESYNC на ПК: фильтр и настоящий поток MAVLink через псевдо-UART.
 * Запуск: desktop/build/mav_sync_test. Плата не нужна.
 */
#include "../src/flight_controller/fc_client.h"
#include <stdio.h>
#include <string>
#include <sys/file.h>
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
    char directory[]="/tmp/vo-fc-test-XXXXXX";
    check(mkdtemp(directory)!=nullptr,"record directory");
    std::string uart=std::string(directory)+"/uart";
    check(symlink(ptsname(fd),uart.c_str())==0,"uart link");
    setenv("VO_RECORD_IMU","1",1);
    check(fc_start(uart.c_str(),115200,-1,1,directory)==0,"start IPC client");
    std::vector<uint8_t> bytes;
    double begin=now(), last=0; MavState state={};
    while(now()-begin<6 && !state.sync_valid) {
        double t=now();
        if(t-last>.02) {
            uint8_t hb[9]={}; hb[4]=1; hb[5]=3; send_packet(fd,0,50,hb,9);
            uint8_t att[28]={}; uint32_t boot=(uint32_t)((t+10)*1000); memcpy(att,&boot,4);
            float roll=.25f; memcpy(att+4,&roll,4); send_packet(fd,30,39,att,28);
            float bad = NAN;
            memcpy(att+4,&bad,4);
            send_packet(fd,30,39,att,28);
            uint8_t hud[20]={};
            bad = INFINITY;
            memcpy(hud+8,&bad,4);
            send_packet(fd,74,20,hud,20);
            uint8_t imu[22]={};
            int16_t az=-1000, gx=500;
            memcpy(imu,&boot,4); memcpy(imu+8,&az,2); memcpy(imu+10,&gx,2);
            send_packet(fd,26,170,imu,sizeof(imu));
            uint8_t pos[28]={}; memcpy(pos,&boot,4); send_packet(fd,33,104,pos,28);
            uint8_t gps[30]={};
            uint64_t gps_time=1700000000000000ULL;
            int32_t lat=473000000,lon=192000000,alt=125000;
            memcpy(gps,&gps_time,8); memcpy(gps+8,&lat,4); memcpy(gps+12,&lon,4); memcpy(gps+16,&alt,4);
            gps[28]=1; gps[29]=8; send_packet(fd,24,24,gps,30);
            gps[28]=3; send_packet(fd,24,24,gps,30);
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
        usleep(1000); fc_latest(&state);
    }
    check(state.sync_valid,"real UART sync");
    check(!state.t_hud && isfinite(state.roll),"invalid HUD/ATT discarded");
    check(fabs(state.sync_offset-10)<.02 && state.sync_rtt<.1,"UART clock offset");
    check(state.att_boot_ms && state.pos_boot_ms && fabs(state.roll+.25)<1e-6,"source stamps");
    FcImuSample samples[16];
    int count=fc_imu_window(state.sync_epoch,state.imu_ms-75,state.imu_ms,samples,16);
    check(count>=2 && fabs(samples[0].acc[2]+9.80665)<.0001 && samples[count-1].gyro[0]==.5f,"IMU units and history");
    check(!fc_imu_window(state.sync_epoch,state.imu_ms,state.imu_ms+200,samples,16),"stale IMU");
    MavState matched={}; double capture=now()-.05;
    fc_frame(&matched,capture);
    check(matched.sync_valid && matched.att_alignment==2,"capture interpolation");
    check(fabs(matched.att_used_boot_s-capture-matched.sync_offset)<1e-6,"capture timestamp");
    fc_frame(&matched,now()-20);
    check(matched.att_alignment==3 && matched.t_att==0,"no data for old frame");
    // Даже при открытом UART прежние углы и позиция перестают подходить к текущему кадру.
    usleep(650000);
    fc_frame(&matched,now());
    check(!matched.t_att && !matched.t_pos,"silent UART has no current aligned sample");
    int competing=open(uart.c_str(),O_RDWR|O_NOCTTY);
    check(competing>=0 && flock(competing,LOCK_EX|LOCK_NB)<0,"single UART owner");
    close(competing);

    unsigned epoch=state.sync_epoch;
    close(fd);
    double deadline=now()+1;
    do { usleep(5000); fc_latest(&state); } while (state.t_att && now()<deadline);
    check(!state.t_att && !state.t_pos && !state.sync_valid,"lost process clears telemetry");
    fd=posix_openpt(O_RDWR|O_NOCTTY|O_NONBLOCK);
    check(fd>=0 && !grantpt(fd) && !unlockpt(fd),"replacement PTY");
    check(unlink(uart.c_str())==0 && !symlink(ptsname(fd),uart.c_str()),"reconnect UART");
    deadline=now()+6;
    do {
        uint8_t hb[9]={}; hb[4]=1; hb[5]=3; send_packet(fd,0,50,hb,9);
        uint8_t att[28]={}; uint32_t boot=1234; memcpy(att,&boot,4); send_packet(fd,30,39,att,28);
        usleep(30000); fc_latest(&state);
    } while (!state.t_att && now()<deadline);
    check(state.att_boot_ms==1234 && state.sync_epoch>epoch && !state.t_pos && !state.sync_valid,
          "restarted owner, clean epoch");
    fc_stop();
    close(fd);
    char line[1024];
    std::string log_path=std::string(directory)+"/mav.csv";
    FILE *log=fopen(log_path.c_str(),"r");
    check(log!=nullptr,"mav.csv");
    int headers=0; bool got_sync=false, got_new=false;
    while(fgets(line,sizeof(line),log)) {
        if(strstr(line,"source_us")) ++headers;
        if(strstr(line,",SYNC,")) got_sync=true;
        if(strstr(line,",1234000,boot,")) got_new=true;
    }
    check(headers==1 && got_sync && got_new,"appended audit from both epochs");
    fclose(log);
    std::string gps_path=std::string(directory)+"/gps_track.csv";
    log=fopen(gps_path.c_str(),"r"); check(log!=nullptr,"gps_track.csv");
    check(fgets(line,sizeof(line),log) && strstr(line,"source_clock"),"GPS header");
    int fixes=0;
    while(fgets(line,sizeof(line),log)) {
        check(strstr(line,",utc,47.3000000,19.2000000,125.000,3,8")!=nullptr,"GPS fix and units");
        ++fixes;
    }
    check(fixes>0,"GPS track");
    fclose(log);
    unlink((std::string(directory)+"/imu.csv").c_str());
    unlink(gps_path.c_str()); unlink(log_path.c_str()); unlink(uart.c_str()); rmdir(directory);
    puts("PASS: UART -> flight_controller -> FC02 -> frame; GPS, restart, exclusivity, log append");
    return 0;
}
