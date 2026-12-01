/** @file host.c
 * @brief Одноразовый стенд RV1106 до загрузки Rockit. Запуск: host worker.bin pair.y. */
#define _FILE_OFFSET_BITS 64
#include "protocol.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>

#define RESET_ADDR 0xff3b8a04u ///< Регистр сброса, используемый vmcu_probe в SDK.
#define BOOT_ADDR 0xff076044u ///< Регистр начального адреса HP_MCU.

/** @brief Измерить время на A7. @return Секунды по монотонным часам. */
static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

/** @brief Отобразить физическую память стенда. @param fd /dev/mem.
 * @param addr Физический адрес. @param size Длина. @return Указатель на первый байт. */
static void *map(int fd, uint32_t addr, size_t size)
{
    size_t off = addr % 4096;
    char *base = mmap(NULL, size + off, PROT_READ|PROT_WRITE, MAP_SHARED, fd, (off_t)(addr-off));
    if (base == MAP_FAILED) { perror("mmap"); exit(2); }
    return base + off;
}

/** @brief Послать сообщение и дождаться ответа с тем же номером.
 * @param box Регистры Mailbox. @param cmd Команда. @param seq Номер сообщения.
 * @return 0 при совпадении команды и номера. */
static int request(volatile uint32_t *box, uint32_t cmd, uint32_t seq)
{
    // DAT публикует новый номер после команды; IRQ в этом тесте отключены.
    __sync_synchronize();
    box[4] = cmd;
    __sync_synchronize();
    box[5] = seq;
    double limit = now()+1;
    while (box[15]!=seq) if (now()>limit) return -1;
    __sync_synchronize();
    int ok = box[14]==cmd && box[15]==seq;

    __sync_synchronize();
    return ok ? 0 : -1;
}

/** @brief Сравнить карту MCU с независимой суммой A7.
 * @param argc Число аргументов. @param argv Прошивка и два кадра Y.
 * @return 0 при полном совпадении всех повторов. */
int main(int argc, char **argv)
{
    if (argc!=3 || access("/sys/module/rockit",F_OK)==0) return 2;
    unsigned char fw[SHARED_OFFSET], pair[2][36][64], saved[8192];
    FILE *f=fopen(argv[1],"rb");
    if (!f) return 2;
    size_t len=fread(fw,1,sizeof(fw),f);
    if (!len || fgetc(f)!=EOF || ferror(f)) return 2;
    fclose(f);
    f=fopen(argv[2],"rb");
    if (!f || fread(pair,sizeof(pair),1,f)!=1 || fgetc(f)!=EOF) return 2;
    fclose(f);
    uint32_t expected[19][33]={0};
    for (int v=0;v<18;v++)
        for (int u=0;u<32;u++)
            for (int y=0;y<19;y++)
                for (int x=0;x<33;x++)
                    expected[y][x] += pair[0][9+v][16+u]*pair[1][y+v][x+u];

    int fd=open("/dev/mem",O_RDWR|O_SYNC);
    if(fd<0) return 2;
    volatile uint32_t *reset=map(fd,RESET_ADDR,4), *boot=map(fd,BOOT_ADDR,4);
    volatile uint32_t *box=map(fd,MBOX_ADDR,0x50);
    unsigned char *ram=map(fd,SRAM_ADDR,sizeof(saved));
    volatile struct job *j=(volatile struct job *)(ram+SHARED_OFFSET);
    printf("initial reset=%08x boot=%08x status=%x/%x\n",*reset,*boot,box[1],box[11]);
    fflush(stdout);
    if ((*reset&0x1e)!=0x1e || ((box[0]|box[1]|box[10]|box[11])&CHANNEL_BIT)) return 3;
    memcpy(saved,ram,sizeof(saved));
    uint32_t boot_saved=*boot;
    int status=1;
    memcpy(ram,fw,len);
    j->ready=0;
    for (int v=0;v<18;v++) memcpy((void *)j->pattern[v],pair[0][v+9]+16,32);
    memcpy((void *)j->current,pair[1],sizeof(j->current));
    box[5]=0; box[15]=0;
    *boot=SRAM_ADDR;
    __sync_synchronize();
    *reset=0x001e0000;
    __sync_synchronize();
    double limit=now()+1;
    while (j->ready!=0x56524d43) if(now()>limit) goto restore;
    if(request(box,PING,1)) goto restore;
    uint32_t first=j->timestamp;
    double t0=now();
    usleep(100000);
    if(request(box,PING,2)) goto restore;
    double hz=(uint32_t)(j->timestamp-first)/(now()-t0);
    if (!(hz>0)) goto restore;
    printf("measured_hz=%.0f\n",hz);
    for(unsigned i=0;i<10;i++){
        // Страница уже содержит входы. В полный интервал включаем их повторную передачу.
        double start=now();
        for (int v=0;v<18;v++) memcpy((void *)j->pattern[v],pair[0][v+9]+16,32);
        memcpy((void *)j->current,pair[1],sizeof(j->current));
        if(request(box,CORRELATE,3+i)) goto restore;
        uint32_t received[19][33];
        memcpy(received,(const void *)j->scores,sizeof(received));
        double ms=(now()-start)*1000;
        int mismatches=0;
        for(int y=0;y<19;y++) for(int x=0;x<33;x++) mismatches+=received[y][x]!=expected[y][x];
        printf("trial=%u cycles=%u calc_ms=%.3f total_ms=%.3f mismatches=%d\n",
               i+1,j->cycles,j->cycles*1000./hz,ms,mismatches);
        if(mismatches) goto restore;
    }
    status=0;
restore:
    printf("exit=%d ready=%08x cmd/seq=%x/%x reply=%x/%x\n",status,j->ready,box[4],box[5],box[14],box[15]);
    *reset=0x001e001e;
    __sync_synchronize();
    usleep(10000);
    box[1]=CHANNEL_BIT; box[11]=CHANNEL_BIT;
    memcpy(ram,saved,sizeof(saved));
    *boot=boot_saved;
    __sync_synchronize();
    return status;
}
