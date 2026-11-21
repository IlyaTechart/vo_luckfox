/** @file m01_test.c
 * @brief Двухминутная диагностика JC02-1 на UART3 при остановленной vo.
 */
#include "m01.h"
#include <unistd.h>

/** @brief Запускает тот же приёмник, что и vo, и освобождает порт через две минуты.
 * @return 0 при завершении или 1 при ошибке запуска.
 */
int main(void)
{
    if (m01_start("/dev/ttyS3") != 0) return 1;
    sleep(120);
    m01_stop();
    return 0;
}
