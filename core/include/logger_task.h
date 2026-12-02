/**
 * @file    logger_task.h
 * @brief   Logs bytes that other tasks send to it to the W25Q.
 *
 * Any task calls logger_write() with a buffer. The bytes go into a stream
 * buffer in RAM and the call returns at once, so a task never waits for the
 * flash. The logger task wakes up whenever bytes arrive, appends them to
 * log.bin and syncs once a second (a power cut loses at most the last second).
 *
 * The file is just the bytes in the order they arrived. If several tasks log
 * different structs, start each struct with an id so they can be told apart
 * when reading the file.
 *
 * The logger always runs. It writes while littlefs is mounted (lfs_app.h) and
 * not paused. Console commands that unmount or format the flash, or remove
 * files, call logger_pause() first and logger_resume() after. While paused,
 * bytes wait in the stream buffer until it is full.
 */

#ifndef LOGGER_TASK_H
#define LOGGER_TASK_H

#include <stdbool.h>
#include <stddef.h>

/** RAM between the tasks and the flash: 16 KB = 200 ms at 400 Hz x 204 B. */
#define LOGGER_BUFFER_SIZE 16384u

/** Name of the log file. */
#define LOGGER_FILE "log.bin"

/** @brief Creates the stream buffer and the logger task. Called by flash_start(). */
void logger_start(void);

/**
 * @brief  Queues bytes to be logged. Never waits for the flash.
 * @param  data  Bytes to log (copied, so the caller can reuse its buffer).
 * @param  len   Number of bytes.
 * @return true if all bytes were queued. false if there was not enough room
 *         or the logger isn't started: nothing is queued then, never half a buffer.
 * @note   Call from tasks, not interrupts.
 */
bool logger_write(const void *data, size_t len);

/**
 * @brief  Closes the log file and stops writing until logger_resume().
 * @note   Waits until the file is closed (about 100 ms). Call before unmounting,
 *         formatting or handing the flash to USB.
 */
void logger_pause(void);

/** @brief Lets the logger reopen the file (once littlefs is mounted) and write again. */
void logger_resume(void);

#endif /* LOGGER_TASK_H */
