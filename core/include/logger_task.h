/**
 * @file    logger_task.h
 * @brief   Logs bytes that other tasks send to it to the W25Q.
 *
 * Any task calls logger_write() with a buffer. The bytes go into a stream
 * buffer in RAM and the call returns at once, so a task never waits for the
 * flash. The logger task wakes up whenever bytes arrive, appends them to
 * log.bin and syncs once a second.
 *
 * The logger always runs. While the UART console is open (logger_pause()) it
 * closes log.bin and throws incoming bytes away, so the console has the flash
 * to itself. logger_resume() goes back to logging.
 *
 */

#ifndef LOGGER_TASK_H
#define LOGGER_TASK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** RAM between the tasks and the flash: 16 KB = 200 ms at 400 Hz x 204 B. */
#define LOGGER_BUFFER_SIZE 16384u

/** Stack of the logger task, in words: littlefs needs a few KB. */
#define LOGGER_STACK_SIZE 1024u

/** Name of the log file. */
#define LOGGER_FILE "log.bin"

/** Blocks left free when the logger stops on a nearly full chip (room for the final sync and close). */
#define LOGGER_RESERVE_BLOCKS 32u

/** Snapshot of the logger */
typedef struct {
    bool     paused;         // paused by the console
    bool     stopped;        // stopped on a write error or a nearly full chip, until logger_resume()
    bool     is_open;        // log.bin is open
    uint32_t bytes_written;  // bytes written since log.bin was last opened
    uint32_t dropped;        // write calls refused
    uint32_t queued;         // bytes in the buffer, not written yet
} logger_status_t;

/** @brief Creates the stream buffer. Call once before vTaskStartScheduler(). */
void logger_init(void);

/** @brief The logger task. Created by shared_main.c. */
void logger_task(void *params);

/**
 * @brief  Queues bytes to be logged. Never waits for the flash.
 * @param  data  Bytes to log (copied, so the caller can reuse its buffer).
 * @param  len   Number of bytes.
 * @return true if all bytes were queued. false if there was not enough room:
 *         nothing is queued then, never half a buffer.
 * @note   Call from tasks, not interrupts.
 */
bool logger_write(const void *data, size_t len);

/**
 * @brief  Closes log.bin and throws away new bytes until logger_resume().
 * @note   Waits until the logger task has closed the file (about 100 ms).
 */
void logger_pause(void);

/** @brief Reopens log.bin (once littlefs is mounted) and logs again. */
void logger_resume(void);

/** @brief Fills *out with the logger's current state. */
void logger_status(logger_status_t *out);

#endif /* LOGGER_TASK_H */