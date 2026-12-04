/**
 * @file    logger_task.c
 * @brief   Logs bytes that other tasks send to it to the W25Q. See logger_task.h.
 */

#include "logger_task.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <stream_buffer.h>
#include <string.h>

#include "nanoprintf.h"

#include "lfs_app.h"
#include "port.h"
#include "w25q_lfs.h"

#define CHUNK_SIZE      4096u   // most bytes written to the file at once
#define SYNC_MS         1000u   // a power cut loses at most this much
#define BLOCK_BYTES     4096u   // one littlefs block = one flash sector
#define RESERVE_BLOCKS  LOGGER_RESERVE_BLOCKS   // stop this many blocks before full; give room for final sync/close when chip is full

/* Stream buffer; storage needs one extra byte (FreeRTOS rule) */
static StaticStreamBuffer_t sb_struct;
static uint8_t              sb_storage[LOGGER_BUFFER_SIZE + 1u];
static StreamBufferHandle_t sb;

/* Stream buffer allows only one writer at a time. */
static StaticSemaphore_t write_mutex_buf;
static SemaphoreHandle_t write_mutex;

/* File buffers */
static uint8_t                file_buf[W25Q_LFS_CACHE_SIZE]; // littlefs has no malloc
static struct lfs_file_config file_cfg = { .buffer = file_buf };
static uint8_t                chunk[CHUNK_SIZE];

/* Logger state */
static struct {
    /* Shared with the console */
    volatile bool started;    // logger task has run at least once
    volatile bool paused;
    volatile bool paused_ack;
    volatile bool stopped;     // logger has stopped; a write failed maybe have happened (chip full)
    volatile uint32_t dropped; // write calls refused: the buffer was full

    /* Logger task only */
    lfs_file_t file;
    bool       is_open;
    TickType_t last_sync;
    uint32_t   budget;         // blocks the file may still use (when it is opened)
    uint32_t   bytes_written;  // bytes written since it was opened
    uint32_t   syncs;          // syncs since it was opened; each sync can cost an extra block
} logger;

void logger_init(void)
{
    write_mutex = xSemaphoreCreateMutexStatic(&write_mutex_buf);
    sb = xStreamBufferCreateStatic(LOGGER_BUFFER_SIZE, 1, sb_storage, &sb_struct); // wake on the first byte
}

bool logger_write(const void *data, size_t len)
{
    if (data == NULL || len == 0u) {
        return false;
    }

    bool ok = false;
    if (xSemaphoreTake(write_mutex, portMAX_DELAY) == pdTRUE) {
        if (xStreamBufferSpacesAvailable(sb) >= len) {
            ok = xStreamBufferSend(sb, data, len, 0) == len;
        }
        if (!ok) {
            logger.dropped++;
        }
        xSemaphoreGive(write_mutex);
    }
    return ok;
}

void logger_pause(void)
{
    logger.paused_ack = false;
    logger.paused     = true;
    if (!logger.started) {
        return; // never ran: no file is open, nothing to wait for
    }
    while (!logger.paused_ack) { // set by the task on its next loop, after closing the file
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void logger_resume(void)
{
    logger.paused = false;
    logger.stopped = false;
}

void logger_status(logger_status_t *out)
{
    out->paused        = logger.paused;
    out->stopped       = logger.stopped;
    out->is_open       = logger.is_open;
    out->bytes_written = logger.bytes_written;
    out->dropped       = logger.dropped;
    out->queued        = (uint32_t)xStreamBufferBytesAvailable(sb);
}

/** Close the file and stop writing until logger_resume() */
static void stop_logging(int err)
{
    (void)lfs_file_close(&lfs, &logger.file);
    logger.stopped = true;

    char msg[96];
    npf_snprintf(msg, sizeof msg, "logger: write failed (error %d%s), logging stopped\r\n",
             err, err == LFS_ERR_NOSPC ? ", flash full" : "");
    WITH_UART(debug,
        HAL_UART_Transmit(uart, (const uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
    );
}

/** How many blocks may it still use? */
static void start_budget(void)
{
    const lfs_ssize_t used = lfs_fs_size(&lfs); // walk the filesystem once
    const uint32_t free_blocks = (used < 0) ? 0u : (uint32_t)lfs_cfg.block_count - (uint32_t)used;
    logger.budget        = (free_blocks > RESERVE_BLOCKS) ? free_blocks - RESERVE_BLOCKS : 0u;
    logger.bytes_written = 0;
    logger.syncs         = 0;
}

void logger_task(void *params)
{
    (void)params;
    logger.started = true;
    logger.is_open = false;
    logger.last_sync = xTaskGetTickCount();

    for (;;) {
        // Acknowledge pause/resume request
        if (logger.paused) {
            if (logger.is_open) {
                (void)lfs_file_close(&lfs, &logger.file); // close = sync
                logger.is_open = false;
            }
            logger.paused_ack = true;
        // Open file if not opened
        } else if (!logger.is_open && !logger.stopped && lfs_mounted) {
            logger.is_open = lfs_file_opencfg(&lfs, &logger.file, LOGGER_FILE,
                                              LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND, &file_cfg) == 0;
            logger.stopped = !logger.is_open;
            if (logger.is_open) {
                start_budget();
                logger.last_sync = xTaskGetTickCount();
            }
        }

        // Sleeps until bytes arrive (or timeout)
        const size_t n = xStreamBufferReceive(sb, chunk, sizeof chunk, pdMS_TO_TICKS(100));
        if (n > 0u && logger.is_open) {
            const lfs_ssize_t w = lfs_file_write(&lfs, &logger.file, chunk, (lfs_size_t)n); // not open: bytes are dropped
            if (w < 0) {
                stop_logging((int)w);
                logger.is_open = false;
            } else {
                logger.bytes_written += (uint32_t)n;
            }
        }

        // Sync in the background
        const TickType_t now = xTaskGetTickCount();
        if (logger.is_open && now - logger.last_sync >= pdMS_TO_TICKS(SYNC_MS)) {
            const int err = lfs_file_sync(&lfs, &logger.file);
            if (err < 0) {
                stop_logging(err);
                logger.is_open = false;
            } else {
                logger.syncs++;
            }
            logger.last_sync = now;
        }

        // close the file if it is nearly full, so no data is lost
        if (logger.is_open && logger.bytes_written / BLOCK_BYTES + logger.syncs + 1u >= logger.budget) {
            (void)lfs_file_close(&lfs, &logger.file);
            logger.is_open = false;
            logger.stopped = true;

            const char *msg = "logger: flash nearly full; " LOGGER_FILE " closed safely; logging stopped\r\n";
            WITH_UART(debug,
                HAL_UART_Transmit(uart, (const uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
            );
        }
    }
}