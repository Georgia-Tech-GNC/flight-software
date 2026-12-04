/**
 * @file    w25q_lfs.h
 * @brief   littlefs block device for the W25Q: fills in the lfs_config that
 *          connects littlefs to the w25q driver, and pre-erases free blocks.
 *
 * @par Usage
 * @code
 *   static lfs_t lfs;
 *   static struct lfs_config cfg;
 *
 *   w25q_lfs_init(&cfg);                    // initializes the chip, fills in cfg
 *   if (lfs_mount(&lfs, &cfg) != 0) {       // no filesystem yet (blank chip)
 *       lfs_format(&lfs, &cfg);
 *       lfs_mount(&lfs, &cfg);
 *   }
 *   w25q_lfs_prepare(&lfs, 1, NULL);        // pre-erase the free blocks (on the pad)
 *   // then the normal littlefs API: lfs_file_open, lfs_file_write, lfs_mkdir, ...
 * @endcode
 *
 * @par Geometry
 *   One littlefs block = one 4 KB erase sector, so a 16 MB chip has 4096 blocks.
 *   read_size and prog_size are 16 B, block_cycles is 500 (wear leveling of
 *   metadata), and the lookahead buffer covers every block (1 bit per block).
 *
 * @par Pre-erase
 *   littlefs erases a block right before it first writes to it, which costs
 *   45 ms (up to 400 ms) in the middle of logging. w25q_lfs_prepare() erases the
 *   free blocks ahead of time and remembers them in a RAM bitmap; the erase
 *   callback then skips those blocks. The bitmap is cleared by w25q_lfs_init(),
 *   so run the prepare step after every boot, format, delete, or USB session.
 *
 * @par Thread safety
 *   littlefs is built with LFS_THREADSAFE. w25q_lfs_init() sets cfg->lock and
 *   cfg->unlock to a recursive FreeRTOS mutex, so every lfs_* call is atomic
 *   and tasks can share one mounted lfs_t. Code that needs several lfs_* calls
 *   (or its own data next to littlefs) to be atomic wraps them in
 *   w25q_lfs_lock() / w25q_lfs_unlock(). Call littlefs only from tasks.
 *
 * This is the deployment version. test/w25q_lfs_prof.h is a copy with the same
 * flash logic that also counts and times every flash operation.
 */

#ifndef W25Q_LFS_H
#define W25Q_LFS_H

#include <stdint.h>

#include "lfs.h"

/**
 * littlefs read, program and per-file cache size in bytes: 256, 512, 1024, 2048
 * or 4096 (must divide 4096). Can be overridden from CMake.
 *
 * RAM cost, all static: 2 x this size for the read and program caches, plus
 * this size per open file. Every open file needs its own cache buffer: pass one
 * with lfs_file_opencfg() (app/lfs_app.c keeps a pool, see lfs_app_open()).
 * littlefs is built with LFS_NO_MALLOC, so lfs_file_open() fails with
 * LFS_ERR_NOMEM instead of using the heap.
 */
#ifndef W25Q_LFS_CACHE_SIZE
#define W25Q_LFS_CACHE_SIZE 4096u
#endif

/** Information for lfs prepping (measured in blocks) */
typedef struct {
    uint32_t in_use;   /* Blocks littlefs is using (left unchanged). */
    uint32_t blank;    /* Free blocks that were already all 0xFF. */
    uint32_t erased;   /* Free blocks erased now. */
    uint32_t dirty;    /* Free blocks left dirty (only when erase_dirty = 0). */
} w25q_lfs_prep_t;

/**
 * @brief  Initializes the W25Q and fills in cfg for it.
 * @param[out] cfg  littlefs configuration. Must stay valid while littlefs is
 *                  mounted (make it static). Any previous content is replaced.
 * @return 0 (LFS_ERR_OK), LFS_ERR_IO if the chip did not initialize, or
 *         LFS_ERR_INVAL if the chip is larger than 16 MB.
 * @note   Also forgets which blocks are pre-erased: run w25q_lfs_prepare() again
 *         after mounting.
 */
int w25q_lfs_init(struct lfs_config *cfg);

/**
 * @brief  Finds which free blocks are blank, and optionally erases the dirty ones.
 *
 * Asks littlefs which blocks are in use (lfs_fs_traverse), reads every other
 * block, and remembers the blank ones so littlefs's later erase of them returns
 * at once. Blocks in use are never touched.
 *
 * @param  lfs          Mounted filesystem (mounted with the cfg from w25q_lfs_init()).
 * @param  erase_dirty  1: also erase the free blocks that are not blank
 *                      (45 ms each). 0: only count them.
 * @param[out] out      What was found; may be NULL.
 * @param  progress     Called with done = 1 .. total as blocks are checked (e.g. to
 *                      draw a progress bar); NULL for none.
 * @return 0, or a negative LFS_ERR_* code.
 * @note   Takes as long as reading the whole free space (seconds to a minute,
 *         depending on the OCTOSPI clock) plus 45 ms per dirty block. Run it
 *         before logging, not during: it holds the littlefs mutex the whole time.
 */
int w25q_lfs_prepare(lfs_t *lfs, int erase_dirty, w25q_lfs_prep_t *out,
                     void (*progress_logger)(uint32_t done, uint32_t total));

/**
 * @brief  Takes the littlefs mutex (the one littlefs takes around every lfs_* call).
 * @return 0, or LFS_ERR_IO from an interrupt or before the scheduler started.
 * @note   Recursive: lfs_* calls inside work. Give it back with w25q_lfs_unlock(),
 *         from the same task, once per successful w25q_lfs_lock().
 */
int w25q_lfs_lock(void);

/** @brief Gives back the littlefs mutex taken by w25q_lfs_lock(). */
void w25q_lfs_unlock(void);

#endif /* W25Q_LFS_H */