/** @file m01_test.c
 * @brief Двухминутная диагностика JC02-1 на UART3 при остановленной vo.
 */
#include <stdio.h>
#include <unistd.h>

/** @brief Запускает тот же приёмник, что и vo, и освобождает порт через две минуты.
 * @return 0 при завершении или 1 при ошибке запуска.
 */
int main(void)
{
    alarm(120);
    execl("/userdata/rangefinder","rangefinder","/dev/ttyS3","-","-",(char *)NULL);
    perror("rangefinder");
    return 1;
}
