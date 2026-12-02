/**
 * @file    console_task.h
 * @brief   UART console for testing the W25Q flash on the target.
 *
 * Always running, at the lowest task priority. It sleeps until a character
 * arrives on the debug UART: the UART receive interrupt (enabled in CubeMX,
 * NVIC "UART7 global interrupt") calls console_uart_rx_isr(), which wakes the
 * task. At start it runs the power-on self-test, then runs one typed line at a
 * time ("fhelp" lists the commands).
 */

#ifndef CONSOLE_TASK_H
#define CONSOLE_TASK_H

/** Stack of the console task, in words (StackType_t). The commands keep their
 *  big buffers static, so 8 KB covers littlefs, the HAL and the printing. */
#define CONSOLE_STACK_SIZE 2048

/** @brief Creates the console task. Called by flash_start() after mounting. */
void console_start(void);

/**
 * @brief  Receive interrupt handler for the debug UART: moves the received
 *         characters into the console's stream buffer and wakes the task.
 * @note   Call from the UART's IRQ handler (stm32h7xx_it.c, USER CODE section),
 *         before HAL_UART_IRQHandler().
 */
void console_uart_rx_isr(void);

#endif /* CONSOLE_TASK_H */
