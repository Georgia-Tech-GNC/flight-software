/**
 * @file    lfs_app.h
 * @brief   The one mounted littlefs instance that the console commands use.
 *
 * Owns the lfs_t and lfs_config (filled in by drivers/w25q/w25q_lfs.c), a pool
 * of static file caches, and the power-on self-test.
 *
 * Threads: every lfs_* call takes the littlefs mutex (LFS_THREADSAFE), and
 * lfs_app_open() / lfs_app_close() hold it while they use the shared pool, so
 * any task may read and write files. Mounting, unmounting, formatting and
 * lfs_mounted are still done by the console task only.
 */

#ifndef LFS_APP_H
#define LFS_APP_H

#include "lfs.h"

/**
 * Set to 1 to let lfs_start() format the chip when it finds no filesystem.
 * Off by default: a filesystem damaged by a bad write would otherwise be wiped
 * on the next boot, with no chance to recover the data.
 */
#ifndef W25Q_FORMAT_IF_EMPTY
#define W25Q_FORMAT_IF_EMPTY 0
#endif

/**
 * 1: pre-erase the free blocks in lfs_start() (the "lfsprep" command), so the
 * logger almost never waits for an erase. It reads the whole free space: a few
 * seconds at the 48 MHz OCTOSPI clock. Set to 0 to boot faster.
 */
#ifndef W25Q_PREPARE_AT_BOOT
#define W25Q_PREPARE_AT_BOOT 1
#endif

/**
 * Files that can be open at the same time. Each one gets a static
 * W25Q_LFS_CACHE_SIZE buffer, so the pool costs LFS_APP_MAX_FILES x 4 KB of RAM
 * at the default cache size. 2 is what "cp" needs.
 */
#ifndef LFS_APP_MAX_FILES
#define LFS_APP_MAX_FILES 2
#endif

/**
 * 1: lfsprep (and the pre-erase at boot) draws a progress bar on the console.
 * 0: no bar, only the summary line.
 */
#ifndef USE_CONSOLE_PROGRESS_BAR
#define USE_CONSOLE_PROGRESS_BAR 1
#endif

extern lfs_t lfs;                  /**< The filesystem. Valid while lfs_mounted is 1. */
extern struct lfs_config lfs_cfg;  /**< Filled in by lfs_app_init(). */
extern int lfs_mounted;            /**< 1 while the filesystem is mounted. */

/**
 * @brief  Initializes the chip and fills in lfs_cfg (w25q_lfs_init()).
 * @return 0, or a negative LFS_ERR_* code.
 * @note   Also forgets the pre-erase map: run lfs_prepare_cmd() after mounting.
 */
int lfs_app_init(void);

/**
 * @brief  Boot-time mount: lfs_app_init(), then lfs_mount().
 *
 * Prints "lfs mounted" or the error. Formats only if W25Q_FORMAT_IF_EMPTY is 1,
 * and pre-erases only if W25Q_PREPARE_AT_BOOT is 1. Also used by "usboff".
 */
void lfs_start(void);

/**
 * @brief  "lfsprep": erases every free block that is not blank, and prints a summary.
 *
 * Afterwards littlefs never waits for an erase until the free space runs out.
 * Run it after boot, format, rm, and USB sessions, before logging.
 */
void lfs_prepare_cmd(void);

/**
 * @brief  Power-on self-test: checks the flash and the filesystem and logs each
 *         check to the UART as PASS, FAIL or SKIP.
 *
 * Call it after lfs_start() (at boot), or type "post". Checks, in order:
 *  1. JEDEC ID is the expected W25Q (EF 40 18 for the 16 MB W25Q128JV).
 *  2. Driver initialized, and its size.
 *  3. Read modes agree: blocks 0 and 1 read with w25q_read() match 1-line
 *     reads. Catches signal problems on the data lines.
 *  4. littlefs mounted, and how full it is.
 *  5. File round trip: writes, syncs and reads back a 64 B file, then deletes it.
 *
 * Read only except check 5, which only touches its own file (/.post). A failed
 * check skips the checks that depend on it. Does nothing in usb mode, because
 * the laptop owns the flash then. Takes about 10-50 ms.
 *
 * @return Number of failed checks (0 means the flash is ready for logging),
 *         or -1 in usb mode (nothing checked).
 */
int post_run(void);

/**
 * @brief  Opens a file with a cache from the static pool: use it instead of
 *         lfs_file_open(), which would malloc the cache.
 *
 * littlefs is built with LFS_NO_MALLOC, so lfs_file_open() without a buffer
 * fails with LFS_ERR_NOMEM. Close the file with lfs_app_close() to give the
 * buffer back.
 *
 * @param  f      File handle, must stay valid until lfs_app_close().
 * @param  path   Path of the file.
 * @param  flags  LFS_O_* flags, as for lfs_file_open().
 * @return 0, LFS_ERR_NOMEM if LFS_APP_MAX_FILES files are already open, or
 *         another negative LFS_ERR_* code from lfs_file_opencfg().
 */
int lfs_app_open(lfs_file_t *f, const char *path, int flags);

/**
 * @brief  Closes a file opened with lfs_app_open() (commits it, like
 *         lfs_file_close()) and returns its buffer to the pool.
 * @param  f  File opened with lfs_app_open().
 * @return 0 or a negative LFS_ERR_* code. The buffer is returned either way.
 */
int lfs_app_close(lfs_file_t *f);

/**
 * @brief  Prints "<what> failed (error N)" on the console.
 * @param  what  What was being done, e.g. "open data.csv".
 * @param  err   Negative LFS_ERR_* code.
 */
void lfs_report(const char *what, int err);

#endif /* LFS_APP_H */
