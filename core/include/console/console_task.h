/**
 * @file    console_task.h
 * @brief   UART console for bench testing the W25Q flash driver on the target.
 *
 * Built only with the CMake option CONSOLE (cmake --preset fc-h725-dev
 * -DCONSOLE=ON). The task mounts littlefs, runs the power-on self-test,
 * then reads commands typed on the debug UART ("fhelp" lists them).
 *
 * The console owns the debug UART input. While it runs, example_task stays
 * suspended so its "Hello, world!" lines don't mix with the console output.
 */

#ifndef CONSOLE_TASK_H
#define CONSOLE_TASK_H

/** Stack of the console task, in words (StackType_t). The commands keep their
 *  big buffers static, so 8 KB covers littlefs, the HAL and the printing. */
#define CONSOLE_STACK_SIZE 2048

/**
 * @brief  FreeRTOS task: mounts the flash, runs post_run(), then runs one typed
 *         line at a time with console_run().
 * @param  _params  Unused.
 */
void console_task(void *_params);

#endif /* CONSOLE_TASK_H */
