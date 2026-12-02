/**
 * @file    lfs_app.c
 * @brief   The mounted littlefs that the logger and the console share. See lfs_app.h.
 */

#include "lfs_app.h"

#include "w25q.h"

#include <stdio.h>
#include <string.h>

#include "console.h"
#include "console_task.h"
#include "init_task.h"
#include "logger_task.h"
#include "port.h"
#include "usb_msc.h"
#include "w25q_lfs.h"

lfs_t lfs;
struct lfs_config lfs_cfg;
int lfs_mounted;

/* Static file caches: littlefs is built with LFS_NO_MALLOC, so every open file
 * gets one of these instead of a malloc'd cache. */
static uint8_t file_buf[LFS_APP_MAX_FILES][W25Q_LFS_CACHE_SIZE];
static struct lfs_file_config file_cfg[LFS_APP_MAX_FILES];
static uint8_t file_used[LFS_APP_MAX_FILES];

/* The pool is shared by every task: the littlefs mutex (recursive) covers
 * finding a free slot, the open and marking it used, as one step. */
int lfs_app_open(lfs_file_t *f, const char *path, int flags)
{
  int err = w25q_lfs_lock();
  if (err != 0) {
    return err;
  }
  err = LFS_ERR_NOMEM;      // stays if every buffer is in use: a file was not closed
  for (uint32_t i = 0; i < LFS_APP_MAX_FILES; i++) {
    if (!file_used[i]) {
      file_cfg[i].buffer = file_buf[i];
      err = lfs_file_opencfg(&lfs, f, path, flags, &file_cfg[i]);
      if (err == 0) {
        file_used[i] = 1;   // only taken when the open worked
      }
      break;
    }
  }
  w25q_lfs_unlock();
  return err;
}

int lfs_app_close(lfs_file_t *f)
{
  int err = w25q_lfs_lock();
  if (err != 0) {
    return err;
  }
  const struct lfs_file_config *cfg = f->cfg;   // read before closing
  err = lfs_file_close(&lfs, f);
  for (uint32_t i = 0; i < LFS_APP_MAX_FILES; i++) {
    if (cfg == &file_cfg[i]) {
      file_used[i] = 0;
    }
  }
  w25q_lfs_unlock();
  return err;
}

void lfs_report(const char *what, int err)
{
  char msg[64];
  snprintf(msg, sizeof msg, "%s failed (error %d)\r\n", what, err);
  uart_print(msg);
}

int lfs_app_init(void)
{
  return w25q_lfs_init(&lfs_cfg);
}

void lfs_start(void)
{
  int err = lfs_app_init();
  if (err == 0) {
    err = lfs_mount(&lfs, &lfs_cfg);
#if W25Q_FORMAT_IF_EMPTY
    if (err == LFS_ERR_CORRUPT) {   // blank chip or no filesystem: format once
      uart_print("no filesystem, formatting...\r\n");
      err = lfs_format(&lfs, &lfs_cfg);
      if (err == 0) {
        err = lfs_mount(&lfs, &lfs_cfg);
      }
    }
#endif
  }
  lfs_mounted = (err == 0);
  if (lfs_mounted) {
    uart_print("lfs mounted\r\n");
#if W25Q_PREPARE_AT_BOOT
    lfs_prepare_cmd();   // pre-erase the free blocks so logging never waits for an erase
#endif
  } else {
    lfs_report("lfs mount", err);
  }
}

void flash_start(void)
{
  lfs_start();       // mount and pre-erase
  logger_start();    // writes whenever littlefs is mounted
  console_start();   // sleeps until something is typed
}

void lfs_prepare_cmd(void)
{
  char msg[112];
  w25q_lfs_prep_t r;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }

  uart_print("checking free blocks, erasing the dirty ones...\r\n");
  const uint32_t t0 = HAL_GetTick();
  const int err = w25q_lfs_prepare(&lfs, 1, &r);
  if (err != 0) { lfs_report("prepare", err); return; }

  snprintf(msg, sizeof msg, "pre-erase: %lu blocks in use, %lu already blank, %lu erased now (%lu ms)\r\n",
           (unsigned long)r.in_use, (unsigned long)r.blank, (unsigned long)r.erased,
           (unsigned long)(HAL_GetTick() - t0));
  uart_print(msg);
}

/*****************************************************************************/
/* Power-on self-test                                                        */
/*****************************************************************************/

#define POST_FILE      "/.post"   // scratch file for the round trip, deleted after
#define POST_FILE_SIZE 64u        // small: stored inline in the metadata, no new block
#define POST_READ_SIZE 256u       // bytes compared per block in the read-mode check

typedef enum { POST_PASS, POST_FAIL, POST_SKIP } post_result_t;

static uint32_t post_failed;

/** Prints one result line, e.g. "  [PASS] flash id      EF 40 18" */
static post_result_t post_log(post_result_t r, const char *check, const char *detail)
{
  static const char *const tag[] = { "PASS", "FAIL", "SKIP" };
  char msg[112];
  snprintf(msg, sizeof msg, "  [%s] %-13s %s\r\n", tag[r], check, detail);
  uart_print(msg);
  if (r == POST_FAIL) {
    post_failed++;
  }
  return r;
}

/** The chip answers with the expected W25Q JEDEC ID. Read before init on purpose:
 *  it shows what is actually on the bus, even if init would refuse it. */
static post_result_t post_jedec_id(void)
{
  uint8_t id[3];
  char detail[64];

  const w25q_err_t err = w25q_read_jedec_id(id);
  if (err != W25Q_OK) {
    snprintf(detail, sizeof detail, "no answer (error %d): wiring, OCTOSPI setup", (int)err);
    return post_log(POST_FAIL, "flash id", detail);
  }
  const int ok = (id[0] == W25Q_MANUFACTURER_JEDEC_ID && id[1] == W25Q_MEMORY_TYPE_JEDEC_ID &&
                  id[2] == W25Q_SIZE_JEDEC_ID);
  if (ok) {
    snprintf(detail, sizeof detail, "%02X %02X %02X", id[0], id[1], id[2]);
  } else {
    snprintf(detail, sizeof detail, "%02X %02X %02X (want %02X %02X %02X: wiring, clock too fast)",
             id[0], id[1], id[2], W25Q_MANUFACTURER_JEDEC_ID, W25Q_MEMORY_TYPE_JEDEC_ID, W25Q_SIZE_JEDEC_ID);
  }
  return post_log(ok ? POST_PASS : POST_FAIL, "flash id", detail);
}

/** The driver is initialized (lfs_start() did it) and knows the size. */
static post_result_t post_driver(void)
{
  char detail[48];
  const uint32_t size = w25q_size();
  if (size == 0u) {
    return post_log(POST_FAIL, "driver init", "not initialized");
  }
  snprintf(detail, sizeof detail, "%lu KB", (unsigned long)(size / 1024u));
  return post_log(POST_PASS, "driver init", detail);
}

/** The main read mode returns the same bytes as a 1-line read. Blocks 0 and 1
 *  hold the superblock, so on a formatted chip this compares real, mixed data. */
static post_result_t post_read_modes(void)
{
  static uint8_t a[POST_READ_SIZE], b[POST_READ_SIZE];
  char detail[64];

  for (uint32_t blk = 0; blk < 2u; blk++) {
    const uint32_t addr = blk * W25Q_SECTOR_SIZE;
    if (w25q_read(addr, a, sizeof a) != W25Q_OK || w25q_read_single(addr, b, sizeof b) != W25Q_OK) {
      return post_log(POST_FAIL, "read modes", "read failed");
    }
    for (uint32_t i = 0; i < sizeof a; i++) {
      if (a[i] != b[i]) {
        snprintf(detail, sizeof detail, "differ at 0x%06lX: %02X vs %02X (1-line)",
                 (unsigned long)(addr + i), a[i], b[i]);
        return post_log(POST_FAIL, "read modes", detail);
      }
    }
  }
  return post_log(POST_PASS, "read modes", "main read = 1-line read, blocks 0-1");
}

/** littlefs is mounted; shows how full it is. */
static post_result_t post_mounted(void)
{
  char detail[64];
  if (!lfs_mounted) {
    return post_log(POST_FAIL, "littlefs", "not mounted (format makes one on a new chip)");
  }
  const lfs_ssize_t used = lfs_fs_size(&lfs);
  if (used < 0) {
    snprintf(detail, sizeof detail, "mounted, size check failed (error %ld)", (long)used);
    return post_log(POST_FAIL, "littlefs", detail);
  }
  snprintf(detail, sizeof detail, "mounted, %ld of %lu blocks used",
           (long)used, (unsigned long)lfs_cfg.block_count);
  return post_log(POST_PASS, "littlefs", detail);
}

/** Write, sync, read back and delete a small file. */
static post_result_t post_file(void)
{
  uint8_t out[POST_FILE_SIZE], in[POST_FILE_SIZE];
  char detail[64];
  lfs_file_t f;
  int err;

  const uint32_t seed = HAL_GetTick();   // different data every run
  for (uint32_t i = 0; i < sizeof out; i++) {
    out[i] = (uint8_t)(seed + i * 37u);
  }

  err = lfs_app_open(&f, POST_FILE, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
  if (err == 0) {
    const lfs_ssize_t n = lfs_file_write(&lfs, &f, out, sizeof out);
    err = (n == (lfs_ssize_t)sizeof out) ? lfs_file_sync(&lfs, &f) : (n < 0 ? (int)n : LFS_ERR_IO);
    const int cerr = lfs_app_close(&f);
    if (err == 0) err = cerr;
  }
  if (err != 0) {
    snprintf(detail, sizeof detail, "write failed (error %d)", err);
    lfs_remove(&lfs, POST_FILE);
    return post_log(POST_FAIL, "file", detail);
  }

  err = lfs_app_open(&f, POST_FILE, LFS_O_RDONLY);
  if (err == 0) {
    const lfs_ssize_t n = lfs_file_read(&lfs, &f, in, sizeof in);
    err = (n == (lfs_ssize_t)sizeof in) ? 0 : (n < 0 ? (int)n : LFS_ERR_IO);
    lfs_app_close(&f);
  }
  const int rerr = lfs_remove(&lfs, POST_FILE);

  if (err != 0) {
    snprintf(detail, sizeof detail, "read back failed (error %d)", err);
    return post_log(POST_FAIL, "file", detail);
  }
  if (memcmp(out, in, sizeof out) != 0) {
    return post_log(POST_FAIL, "file", "read back different data");
  }
  if (rerr != 0) {
    snprintf(detail, sizeof detail, "delete failed (error %d)", rerr);
    return post_log(POST_FAIL, "file", detail);
  }
  snprintf(detail, sizeof detail, "%u B write, sync, read back, delete", (unsigned)POST_FILE_SIZE);
  return post_log(POST_PASS, "file", detail);
}

int post_run(void)
{
  char msg[80];

  if (usb_msc_ready()) {
    uart_print("FLASH POST: skipped, the laptop owns the flash (usboff first)\r\n");
    return -1;
  }

  post_failed = 0;
  const uint32_t t0 = HAL_GetTick();
  uart_print("FLASH POST\r\n");

  // each check needs the ones before it to pass
  const int id_ok   = (post_jedec_id() == POST_PASS);
  const int chip_ok = id_ok && (post_driver() == POST_PASS);
  if (!id_ok) {
    post_log(POST_SKIP, "driver init", "no flash");
  }
  const int read_ok = chip_ok && (post_read_modes() == POST_PASS);
  if (!chip_ok) {
    post_log(POST_SKIP, "read modes", "flash not working");
  }
  const int fs_ok = read_ok && (post_mounted() == POST_PASS);
  if (!read_ok) {
    post_log(POST_SKIP, "littlefs", "flash not working");
  }
  if (fs_ok) {
    post_file();
  } else {
    post_log(POST_SKIP, "file", "littlefs not mounted");
  }

  snprintf(msg, sizeof msg, "POST %s: %lu failed (%lu ms)\r\n",
           post_failed == 0u ? "PASSED" : "FAILED",
           (unsigned long)post_failed, (unsigned long)(HAL_GetTick() - t0));
  uart_print(msg);
  return (int)post_failed;
}
