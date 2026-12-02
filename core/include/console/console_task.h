/**
 * @file    console_task.h
 * @brief   UART console for testing the W25Q flash on the target.
 *
 * The task always runs, at the lowest task priority, but stays quiet while
 * the logger logs: it only listens for the word "console" + Enter on the debug
 * UART. Then it pauses the logger, runs the power-on self-test and runs one
 * typed line at a time ("fhelp" lists the commands) until "exit", which
 * resumes the logger.
 *
 * shared_main.c creates the task; init_task resumes it after mounting the flash.
 */

#ifndef CONSOLE_TASK_H
#define CONSOLE_TASK_H

/** Stack of the console task, in words. The commands keep their
 *  big buffers static, so 8 KB covers littlefs, the HAL and the printing. */
#define CONSOLE_STACK_SIZE 2048

/** @brief The console task. Created by shared_main.c. */
void console_task(void *_params);

/**
 * @brief  Leaves console mode and resumes the logger ("exit" command).
 * @note   Refuses while the flash is in usb mode (usboff first).
 */
void console_exit(void);

#endif /* CONSOLE_TASK_H */
