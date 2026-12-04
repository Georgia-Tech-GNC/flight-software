/**
 * @file    logger_task.c
 * @brief   Logs bytes that other tasks send to it to the W25Q. See logger_task.h.
 */

#include "logger_task.h"

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <stream_buffer.h>

#include "globals.h"
#include "nanoprintf.h"

#include "lfs_app.h"
#include "port.h"
#include "w25q_lfs.h"

#define CHUNK_SIZE  4096u    // most bytes written to the file at once
#define SYNC_MS     1000u    // a power cut loses at most this much

/* Stream buffer; storage needs one extra byte (FreeRTOS rule) */
static StaticStreamBuffer_t sb_struct;
static __attribute__((section(".dma"))) uint8_t sb_storage[LOGGER_BUFFER_SIZE + 1u];
static StreamBufferHandle_t sb;

/* Stream buffer allows only one writer at a time. */
static StaticSemaphore_t write_mutex_buf;
static SemaphoreHandle_t write_mutex;

/* File */
static lfs_file_t             file;
static uint8_t                file_buf[W25Q_LFS_CACHE_SIZE]; // littlefs has no malloc
static struct lfs_file_config file_cfg = { .buffer = file_buf };
static uint8_t                chunk[CHUNK_SIZE];

static volatile bool started; // logger task has run at least once
static volatile bool paused;
static volatile bool paused_ack;
static volatile bool stopped; // a write failed (chip full)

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
        xSemaphoreGive(write_mutex);
    }
    return ok;
}

void logger_pause(void)
{
    paused_ack = false;
    paused     = true;
    if (!started) {
        return; // never ran: no file is open, nothing to wait for
    }
    while (!paused_ack) { // set by the task on its next loop, after closing the file
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void logger_resume(void)
{
    paused = false;
    stopped = false;
}

/** close the file and stop writing until logger_resume() */
static void stop_logging(int err)
{
    (void)lfs_file_close(&lfs, &file);
    stopped = true;

    char msg[96];
    npf_snprintf(msg, sizeof msg, "logger: write failed (error %d%s), logging stopped\r\n",
             err, err == LFS_ERR_NOSPC ? ", flash full" : "");
    WITH_UART(debug,
        HAL_UART_Transmit(uart, (const uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
    );
}

void logger_task(void *params)
{
    (void)params;
    started = true;
    bool is_open = false;
    TickType_t last_sync = xTaskGetTickCount();

    for (;;) {
        if (paused) {
            if (is_open) {
                (void)lfs_file_close(&lfs, &file); // close = sync
                is_open = false;
            }
            paused_ack = true;
        } else if (!is_open && !stopped && lfs_mounted) {
            is_open = lfs_file_opencfg(&lfs, &file, LOGGER_FILE,
                                       LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND, &file_cfg) == 0;
            stopped = !is_open; 
        }

        // Sleeps until bytes arrive (or timeout)
        const size_t n = xStreamBufferReceive(sb, chunk, sizeof chunk, pdMS_TO_TICKS(100));
        if (n > 0u && is_open) {
             const lfs_ssize_t w = lfs_file_write(&lfs, &file, chunk, (lfs_size_t)n); // not open: bytes are dropped
            if (w < 0) {
                stop_logging((int)w);
                is_open = false;
            }
        }

        const TickType_t now = xTaskGetTickCount();
        if (is_open && now - last_sync >= pdMS_TO_TICKS(SYNC_MS)) {
            const int err = lfs_file_sync(&lfs, &file);
            if (err < 0) {
                stop_logging(err);
                is_open = false;
            }
            last_sync = now;
        }
    }
}

int64_t get_free_lfs_space() {
    if (!lfs_mounted) { return -1; }
    const lfs_ssize_t used = lfs_fs_size(&lfs);
    if (used < 0) { return -1; }

    const unsigned int used_blocks = (unsigned int) used;
    unsigned int total_blocks = lfs_cfg.block_count;
    if (used_blocks > total_blocks) { return 0; }
    return (int64_t)(total_blocks - used_blocks) * lfs_cfg.block_size;
}