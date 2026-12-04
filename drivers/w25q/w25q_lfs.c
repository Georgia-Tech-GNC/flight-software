/**
 * @file    w25q_lfs.c
 * @brief   littlefs block device on the W25Q, deployment version. See w25q_lfs.h.
 *
 * Callbacks: bd_read -> w25q_read, bd_prog -> w25q_program_page (split at 256 B
 * page boundaries), bd_erase -> w25q_erase_sector unless the block is known to be
 * blank, bd_sync -> nothing (every operation already waits for the chip).
 * lock/unlock -> a recursive FreeRTOS mutex (littlefs is built with LFS_THREADSAFE).
 *
 * Two locks, always taken in this order: the littlefs mutex (one lfs_* call),
 * then the OCTOSPI bus mutex (one flash command, inside w25q.c).
 *
 * test/w25q_lfs_prof.c is a copy with counters added. Any change to the flash
 * logic here must also go into that file.
 */

#include "w25q_lfs.h"

#include <string.h>

#include "w25q.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#define BLOCK_SIZE   W25Q_SECTOR_SIZE   // one littlefs block = one 4 KB erase sector
#define MAX_BLOCKS   4096u              // largest supported chip: 16 MB
#define READ_SIZE    16u
#define PROG_SIZE    16u                // small writes get padded to this
#define BLOCK_CYCLES 500                // wear leveling: move metadata after this many erases

static uint8_t read_buf[W25Q_LFS_CACHE_SIZE];
static uint8_t prog_buf[W25Q_LFS_CACHE_SIZE];
static uint8_t lookahead_buf[MAX_BLOCKS / 8u] __attribute__((aligned(4)));   // 1 bit per block

/* Blocks known to be all 0xFF right now, 1 bit each. Filled by w25q_lfs_prepare(),
 * set after a real erase, cleared as soon as littlefs programs into the block.
 * RAM only: after a reboot nothing is trusted until w25q_lfs_prepare() checks again. */
static uint8_t erased_map[MAX_BLOCKS / 8u];
static uint32_t s_block_count;

static int is_erased(lfs_block_t b) {
    return (erased_map[b >> 3] >> (b & 7u)) & 1u;
}

static void set_erased(lfs_block_t b, int on) {
    if (on) {
        erased_map[b >> 3] |= (uint8_t)(1u << (b & 7u));
    } else {
        erased_map[b >> 3] &= (uint8_t)~(1u << (b & 7u));
    }
}

static int to_lfs_err(w25q_err_t err) {
    switch (err) {
    case W25Q_OK:        return LFS_ERR_OK;
    case W25Q_ERR_PARAM: return LFS_ERR_INVAL;
    default:             return LFS_ERR_IO;
    }
}

/*****************************************/
/***** littlefs callbacks *****/
/*****************************************/

static int bd_read(const struct lfs_config *c, lfs_block_t block,
                   lfs_off_t off, void *buffer, lfs_size_t size) {
    (void)c;
    return to_lfs_err(w25q_read(block * BLOCK_SIZE + off, buffer, size));
}

static int bd_prog(const struct lfs_config *c, lfs_block_t block,
                   lfs_off_t off, const void *buffer, lfs_size_t size) {
    (void)c;
    set_erased(block, 0);   // cleared first, so a failed prog is never trusted as blank
    // A prog can cross a 256 byte page boundary, and the chip programs one page at a time
    uint32_t addr = block * BLOCK_SIZE + off;
    const uint8_t *src = buffer;
    while (size > 0u) {
        const lfs_size_t room  = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);
        const lfs_size_t chunk = size < room ? size : room;
        const w25q_err_t err = w25q_program_page(addr, src, chunk);
        if (err != W25Q_OK) {
            return to_lfs_err(err);
        }
        addr += chunk;
        src  += chunk;
        size -= chunk;
    }
    return LFS_ERR_OK;
}

static int bd_erase(const struct lfs_config *c, lfs_block_t block) {
    (void)c;
    if (is_erased(block)) {
        return LFS_ERR_OK;   // already blank (pre-erased): nothing to wait for
    }
    const int err = to_lfs_err(w25q_erase_sector(block * BLOCK_SIZE));
    if (err == LFS_ERR_OK) {
        set_erased(block, 1);
    }
    return err;
}

/* Every program and erase waits until the chip is done, so there is nothing to flush */
static int bd_sync(const struct lfs_config *c) {
    (void)c;
    return LFS_ERR_OK;
}

/*****************************/
/***** littlefs lock *****/
/*****************************/

/* Recursive, so a caller that holds it (w25q_lfs_prepare, lfs_app_open) can
 * still call littlefs, which takes it again through cfg->lock. */
static StaticSemaphore_t s_lfs_mutex_buf;
static SemaphoreHandle_t s_lfs_mutex;

int w25q_lfs_lock(void) {
    if (xPortIsInsideInterrupt() || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return LFS_ERR_IO;   // a mutex can only be taken by a running task
    }
    taskENTER_CRITICAL();    // created on first use; no two tasks can create it twice
    if (s_lfs_mutex == NULL) {
        s_lfs_mutex = xSemaphoreCreateRecursiveMutexStatic(&s_lfs_mutex_buf);
    }
    taskEXIT_CRITICAL();
    return xSemaphoreTakeRecursive(s_lfs_mutex, portMAX_DELAY) == pdTRUE ? LFS_ERR_OK : LFS_ERR_IO;
}

void w25q_lfs_unlock(void) {
    (void)xSemaphoreGiveRecursive(s_lfs_mutex);
}

/* LFS_THREADSAFE callbacks: littlefs calls these around every lfs_* function */
static int cfg_lock(const struct lfs_config *c) {
    (void)c;
    return w25q_lfs_lock();
}

static int cfg_unlock(const struct lfs_config *c) {
    (void)c;
    w25q_lfs_unlock();
    return LFS_ERR_OK;
}

/*****************************/
/***** Public *****/
/*****************************/

static int lfs_init_locked(struct lfs_config *cfg) {
    const w25q_err_t err = w25q_init();
    if (err != W25Q_OK) {
        return to_lfs_err(err);
    }

    const uint32_t block_count = w25q_size() / BLOCK_SIZE;
    if (block_count == 0u || block_count > MAX_BLOCKS) {
        return LFS_ERR_INVAL;
    }
    s_block_count = block_count;
    memset(erased_map, 0, sizeof erased_map);   // nothing is known blank until w25q_lfs_prepare()

    memset(cfg, 0, sizeof *cfg);
    cfg->read  = bd_read;
    cfg->prog  = bd_prog;
    cfg->erase = bd_erase;
    cfg->sync  = bd_sync;

    cfg->read_size      = READ_SIZE;
    cfg->prog_size      = PROG_SIZE;
    cfg->block_size     = BLOCK_SIZE;
    cfg->block_count    = block_count;
    cfg->block_cycles   = BLOCK_CYCLES;
    cfg->cache_size     = W25Q_LFS_CACHE_SIZE;
    cfg->lookahead_size = ((block_count + 63u) / 64u) * 8u;   // 1 bit per block, multiple of 8 bytes

    cfg->read_buffer      = read_buf;
    cfg->prog_buffer      = prog_buf;
    cfg->lookahead_buffer = lookahead_buf;

    cfg->lock   = cfg_lock;
    cfg->unlock = cfg_unlock;
    return LFS_ERR_OK;
}

int w25q_lfs_init(struct lfs_config *cfg) {
    int err = w25q_lfs_lock();   // the erase map and caches are shared with any mounted lfs_t
    if (err == LFS_ERR_OK) {
        err = lfs_init_locked(cfg);
        w25q_lfs_unlock();
    }
    return err;
}

/* lfs_fs_traverse callback: littlefs is using this block */
static int mark_used(void *data, lfs_block_t block) {
    if (block < MAX_BLOCKS) {
        uint8_t *used = data;
        used[block >> 3] |= (uint8_t)(1u << (block & 7u));
    }
    return 0;
}

/** Reads the whole block and sets *blank if every byte is 0xFF */
static int block_is_blank(lfs_block_t block, int *blank) {
    static uint8_t buf[256];
    for (uint32_t off = 0; off < BLOCK_SIZE; off += sizeof buf) {
        const w25q_err_t err = w25q_read(block * BLOCK_SIZE + off, buf, sizeof buf);
        if (err != W25Q_OK) {
            return to_lfs_err(err);
        }
        for (uint32_t i = 0; i < sizeof buf; i++) {
            if (buf[i] != 0xFFu) {
                *blank = 0;
                return LFS_ERR_OK;
            }
        }
    }
    *blank = 1;
    return LFS_ERR_OK;
}

static int prepare_locked(lfs_t *lfs, int erase_dirty, w25q_lfs_prep_t *out, 
                          void (*progress_logger)(uint32_t done, uint32_t total)) {
    static uint8_t used[MAX_BLOCKS / 8u];
    w25q_lfs_prep_t r = {0};

    // Ask littlefs which blocks are used
    memset(used, 0, sizeof used);
    int err = lfs_fs_traverse(lfs, mark_used, used);
    if (err < 0) {
        return err;
    }

    for (lfs_block_t b = 0; b < s_block_count; b++) {
        if(progress_logger) // Chip prep can take a few minutes; user can define a progress logger for real-time feedback
            progress_logger(b + 1u, s_block_count);
        if ((used[b >> 3] >> (b & 7u)) & 1u) {
            set_erased(b, 0);   // in use so don't touch
            r.in_use++;
            continue;
        }
        int blank = 0;
        err = block_is_blank(b, &blank);
        if (err < 0) {
            return err;
        }
        if (blank) {
            r.blank++;
        } else if (erase_dirty) {
            err = to_lfs_err(w25q_erase_sector(b * BLOCK_SIZE));
            if (err < 0) {
                return err;
            }
            blank = 1;
            r.erased++;
        } else {
            r.dirty++;
        }
        set_erased(b, blank);
    }

    if (out != NULL) {
        *out = r;
    }
    return LFS_ERR_OK;
}

int w25q_lfs_prepare(lfs_t *lfs, int erase_dirty, w25q_lfs_prep_t *out,
                     void (*progress_logger)(uint32_t done, uint32_t total)) {
    int err = w25q_lfs_lock();
    if (err == LFS_ERR_OK) {
        err = prepare_locked(lfs, erase_dirty, out, progress_logger);
        w25q_lfs_unlock();
    }
    return err;
}

