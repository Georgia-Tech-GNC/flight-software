/**
 * @file    logger_task.c
 * @brief   Logs bytes that other tasks send to it to the W25Q. See logger_task.h.
 */

#include "logger_task.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "task.h"

#include "lfs_app.h"
#include "w25q_lfs.h"

#define CHUNK_SIZE  4096u    // most bytes written to the file at once
#define SYNC_MS     1000u    // a power cut loses at most this much
#define STACK_SIZE  1024u    // words: littlefs needs a few KB

/* Task */
static StaticTask_t tcb;
static StackType_t  stack[STACK_SIZE];

/* Stream buffer: storage needs one extra byte (FreeRTOS rule) */
static StaticStreamBuffer_t sb_struct;
static uint8_t              sb_storage[LOGGER_BUFFER_SIZE + 1u];
static StreamBufferHandle_t sb;

/* A stream buffer allows only one writer at a time: tasks take turns with this.
 * It is held for a memcpy only, never while the flash is busy. */
static StaticSemaphore_t write_mutex_buf;
static SemaphoreHandle_t write_mutex;

/* File */
static lfs_file_t             file;
static uint8_t                file_buf[W25Q_LFS_CACHE_SIZE];   // littlefs has no malloc
static struct lfs_file_config file_cfg = { .buffer = file_buf };
static uint8_t                chunk[CHUNK_SIZE];

static volatile bool paused;    // set by logger_pause(), cleared by logger_resume()
static volatile bool is_open;   // the logger task has the file open

bool logger_write(const void *data, size_t len)
{
    if (sb == NULL || data == NULL || len == 0u) {
        return false;
    }

    bool ok = false;
    if (xSemaphoreTake(write_mutex, portMAX_DELAY) == pdTRUE) {
        // All or nothing: a half-written struct would shift every byte after it
        if (xStreamBufferSpacesAvailable(sb) >= len) {
            ok = xStreamBufferSend(sb, data, len, 0) == len;
        }
        xSemaphoreGive(write_mutex);
    }
    return ok;
}

void logger_pause(void)
{
    paused = true;
    for (uint32_t i = 0; i < 200u && is_open; i++) {   // the task notices within 100 ms
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void logger_resume(void)
{
    paused = false;
}

static void logger_task(void *params)
{
    (void)params;
    TickType_t last_sync = xTaskGetTickCount();

    for (;;) {
        // Open or close the file to match the mount and the pause flag
        if (is_open && paused) {
            (void)lfs_file_close(&lfs, &file);   // close = final sync
            is_open = false;
        } else if (!is_open && !paused && lfs_mounted) {
            is_open = lfs_file_opencfg(&lfs, &file, LOGGER_FILE,
                                       LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND, &file_cfg) == 0;
        }
        if (!is_open) {
            vTaskDelay(pdMS_TO_TICKS(100));      // bytes wait in the stream buffer
            continue;
        }

        // Sleeps until bytes arrive (or 100 ms pass, so syncs and pauses still happen)
        const size_t n = xStreamBufferReceive(sb, chunk, sizeof chunk, pdMS_TO_TICKS(100));
        if (n > 0u) {
            (void)lfs_file_write(&lfs, &file, chunk, (lfs_size_t)n);
        }

        const TickType_t now = xTaskGetTickCount();
        if (now - last_sync >= pdMS_TO_TICKS(SYNC_MS)) {
            (void)lfs_file_sync(&lfs, &file);
            last_sync = now;
        }
    }
}

void logger_start(void)
{
    write_mutex = xSemaphoreCreateMutexStatic(&write_mutex_buf);
    sb = xStreamBufferCreateStatic(LOGGER_BUFFER_SIZE, 1, sb_storage, &sb_struct);   // wake on the first byte
    (void)xTaskCreateStatic(logger_task, "Logger", STACK_SIZE, NULL,
                            tskIDLE_PRIORITY + 1u, stack, &tcb);
}
