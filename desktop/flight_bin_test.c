/** @file flight_bin_test.c
 * @brief Пишет один набор данных в обоих режимах для побайтного сравнения на ПК. Запуск через CTest.
 */
#include "../src/record/flight_codec.h"
#include "../src/record/record_io.h"
#include <limits.h>
#include <math.h>
#include <stdlib.h>

/** @brief Сгенерировать каналы, включая нулевые байты, длинные порции и границы чисел.
 * @param argc Число аргументов. @param argv Каталог, бинарный режим, период порции.
 * @return 0 при успешной записи.
 */
int main(int argc, char **argv)
{
    if (argc != 4 || chdir(argv[1]) || record_start_mode(".", atoi(argv[3]), 5000)) return 1;
    if (atoi(argv[2]) && record_binary_start()) return 2;
    char probe[32];
    if (flight_binary() && flight_pack(probe,sizeof(probe),0,"%d%%",50)!=3) return 10;
    FILE *video = record_open("video.h265","wb"), *index = record_open("video_index.csv","w");
    FILE *pts = record_open("points.bin","wb"), *raw = record_open("range_uart.log","w");
    FILE *imu = record_open("imu.csv","w"), *mav = record_open("mav.csv","w");
    FILE *track = record_open("track.csv","w"), *status = record_open("status.log","w");
    FILE *corr = record_open("ccorr.csv","w"), *frames = record_open("frames.csv","w");
    if (!corr || !frames) return 3;
    LOG_ROW(corr,Corr,15);
    LOG_ROW(corr,Reference,14,40.125);
    LOG_ROW(corr,Attempt,"pair","ok",64,36);
    fputc(',',corr);
    LOG_ROW(corr,Value,1.23456789);
    fputc('\n',corr);
    LOG_ROW(frames,Frame,1,2.15,1,"OK",5.1,8.0,75.75,0,0,0,0,0,"-",0.5,0.0,3,11.25,2.0);
    LOG_ROW(frames,Attitude,-7.0,10.05,56.125);
    LOG_ROW(frames,Altitude,21.5);
    LOG_ROW(frames,Age,13.2);
    LOG_ROW(frames,FrameEnd,"phase",0.3,0.85,1.0,3.5,10.5,1,0,1123456789ULL,1.0,1,2.0,0.001,
            2u,3u,4u,1.0,2.0,1,1,2.0,4.0,0.2,55.123,0.013);
    if (!video || !index || !pts || !raw || !imu || !mav || !track || !status) return 3;
    fputs("video_index,frame,capture_ns,encoder_pts_us,byte_offset,byte_length,camera_sequence\n",index);
    if (record_bind_video(video,index)) return 4;
    unsigned char all[9601];
    for (size_t i=0; i<sizeof(all); ++i) all[i] = i;
    fwrite(all,1,sizeof(all),pts);
    LOG_ROW(raw,Raw,ULLONG_MAX,9999999999ULL,"RX",sizeof(all));
    flight_hex(raw,all,sizeof(all));
    LOG_ROW(track,TrackInfo,67.123456,0.2,1920);
    LOG_ROW(status,StatusTrack,1.5,-3.5,4.1,9.7,22.3,"laser");
    for (int i = 0; i < 400; ++i) {
        char row[256];
        int n = LOG_PACK(row,Index,(unsigned long long)i,i,100000000000ULL+i,
                         100000000ULL+i,4ULL*i,(size_t)4,(unsigned)i);
        if (n <= 0 || (size_t)n >= sizeof(row)) return 5;
        int sent = record_video(all,4,row,n);
        if (sent < 0) return 6;
        if (!sent) {
            fwrite(all,1,4,video);
            fwrite(row,1,n,index);
        }
        LOG_ROW(imu,Imu,1.123456789+i,UINT_MAX,1u,-0.0,0.1,0.25,-1.5,NAN,INFINITY);
        LOG_ROW(mav,Mav,4.5+i,"ATT");
        n = LOG_PACK(row,Att,2.25,-0.75,-125.25);
        if (n <= 0 || (size_t)n >= sizeof(row)) return 7;
        fwrite(row,1,n,mav);
        LOG_ROW(mav,MavEnd,ULLONG_MAX,"boot",INT_MIN,-0.0005,1.125,4u,LLONG_MIN,LLONG_MAX);
        LOG_ROW(track,Track,12.5+i,"OK",2.0,-1.5,3.0,4.0,"jc02",i,5.0,6.0,"ok",1ULL,2ULL,
                7.0,8.0,9.0,10.0,"optical",11.0,12.0,13.0);
    }
    return record_finish() ? 8 : 0;
}
