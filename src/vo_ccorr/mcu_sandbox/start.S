/** @file start.S
 * @brief Старт в штатной SRAM: вершина стека и переход в функцию worker. */
.section .text.start,"ax"
.global _start
_start:
    li sp, 0xff700000
    tail worker
