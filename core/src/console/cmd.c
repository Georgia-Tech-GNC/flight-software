/**
 * @file    cmd.c
 * @brief   The console commands. console.c maps the typed names to these
 *          functions; each one prints its own result on the UART.
 *
 * Groups: USB drive (usbon, usboff), raw flash (ftest, fscan), littlefs (ls,
 * format, mount, unmount, lfsstress, lfsprep, post), files (read, xxd, cp, mv,
 * rm, write, mkdir), logging (logcsv, logbin, logstat) and fhelp. The littlefs
 * commands use the filesystem mounted by lfs_start() (lfs_app.c). All of them run in the console task.
 */


#include "cmd.h"

#include "w25q.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "console.h"
#include "console_task.h"
#include "lfs_app.h"
#include "logger_task.h"
#include "port.h"
#include "usb_msc.h"


/***************************/
/***** USB drive *****/
/***************************/

// "usbon": the board lets go of littlefs, the laptop gets the flash over USB
void cmd_usbon(void)
{
  if (usb_msc_ready())   { uart_print("already in usb mode\r\n"); return; }
  if (w25q_size() == 0u) { uart_print("flash not initialized\r\n"); return; }

  if (lfs_mounted) {
    lfs_unmount(&lfs);   // board lets go of the filesystem first
    lfs_mounted = 0;
  }
  if (usb_msc_set_ready(1) != 0) {   // takes the OCTOSPI mutex: from now on the USB interrupt uses the flash
    uart_print("could not take the flash bus, mounting littlefs again\r\n");
    lfs_start();
    return;
  }
  uart_print("usb mode: the drive is on the laptop now.\r\n"
             "Use fusb.py --ls / --read there, then type usboff.\r\n");
}

// "usboff": the laptop loses the flash, the board mounts littlefs again
void cmd_usboff(void)
{
  if (!usb_msc_ready()) { uart_print("not in usb mode\r\n"); return; }

  if (usb_msc_set_ready(0) != 0) {   // the USB interrupt stops, the mutex is given back
    uart_print("could not give the flash bus back\r\n");
    return;
  }
  uart_print("usb mode off, mounting littlefs again\r\n");
  lfs_start();           // mount + pre-erase: the laptop may have left dirty free blocks
}

/***************************************/
/***** Raw flash *****/
/***************************************/

// "ftest": erases the last sector, writes a message, reads it back every way.
// Wrecks whatever littlefs had in the last block, so run "format" after it.
void cmd_ftest(void)
{
  w25q_err_t err;
  uint8_t ic[3];

  char msg[96];
    
  err= w25q_read_jedec_id(ic);
  if (err != W25Q_OK) {
    snprintf(msg, sizeof msg, "flash read_jedec_id failed (error %d)\r\n", (int)err);
    uart_print(msg);
    return;
  }
  snprintf(msg, sizeof msg, "init code: %x, %x, %x\r\n", ic[0], ic[1], ic[2]);
  uart_print(msg);

  err = w25q_init();
  if (err != W25Q_OK) {
    snprintf(msg, sizeof msg, "flash init failed (error %d)\r\n", (int)err);
    uart_print(msg);
    return;
  }
  snprintf(msg, sizeof msg, "flash found: %lu bytes\r\n", (unsigned long)w25q_size());
  uart_print(msg);

  const uint32_t addr = w25q_size() - W25Q_SECTOR_SIZE;   // last 4 KB sector
  const char text[] = "hello flash flash \xEE\xF5\xF1\xF0\x00\x01";
  uint8_t back[sizeof text + 1];   // +1 so a bad read still prints with a '\0' at the end

  // the read functions to try, all with the same signature
  const struct {
    const char *name;
    w25q_err_t (*read)(uint32_t addr, uint8_t *buf, size_t len);
  } reads[] = {
    { "single",   w25q_read_single },
    { "dual out", w25q_read_dual_out },
    { "dual io",  w25q_read_dual_io },
    { "quad out", w25q_read_quad_out },
    { "quad io",  w25q_read_quad_io },
  };

  err = w25q_erase_sector(addr);
  if (err == W25Q_OK) err = w25q_program_page(addr, (const uint8_t *)text, sizeof text);
  if (err != W25Q_OK) {
    snprintf(msg, sizeof msg, "flash erase/write failed (error %d)\r\n", (int)err);
    uart_print(msg);
    return;
  }

  for (size_t i = 0; i < sizeof reads / sizeof reads[0]; i++) {
    memset(back, 0, sizeof back);
    err = reads[i].read(addr, back, sizeof text);
    if (err != W25Q_OK) {
      snprintf(msg, sizeof msg, "%s read failed (error %d)\r\n", reads[i].name, (int)err);
    } else {
      snprintf(msg, sizeof msg, "%-8s read back \"%s (x%x x%x x%x x%x x%x x%x)\": %s\r\n", reads[i].name, (const char *)back,
               back[sizeof text - 6], back[sizeof text - 5], back[sizeof text - 4], back[sizeof text - 3], back[sizeof text - 2], back[sizeof text - 1],
               memcmp(text, back, sizeof text) == 0 ? "PASS" : "FAIL");
    }
    uart_print(msg);
    
    if (err == W25Q_OK && memcmp(text, back, sizeof text) != 0) {
      snprintf(msg, sizeof msg, "         hex: %02X %02X %02X %02X (want 68 65 6C 6C)\r\n",
               back[0], back[1], back[2], back[3]);
      uart_print(msg);
    }
  }
  
  const uint8_t widths[] = {1, 2, 4};
  for (size_t i = 0; i < sizeof widths; i++) {
    uint8_t id[2] = {0};
    err = w25q_read_mfr_dev_id(widths[i], id);
    snprintf(msg, sizeof msg, "ID %u-line: %02X %02X (want %02X %02X, err %d)\r\n",
             widths[i], id[0], id[1], W25Q_MANUFACTURER_JEDEC_ID,
             (uint8_t)(W25Q_SIZE_JEDEC_ID - 1u), (int)err);
    uart_print(msg);
  }

}

/** Number of bytes in p that are not 0xFF */
static uint32_t count_not_ff(const uint8_t *p, uint32_t n)
{
  uint32_t c = 0;
  for (uint32_t i = 0; i < n; i++) {
    if (p[i] != 0xFFu) {
      c++;
    }
  }
  return c;
}

// "fscan": reads the whole chip and lists every 4 KB block that is not all 0xFF.
// Read only, safe with littlefs mounted. For the first 256 bytes that aren't blank
// it reads them 3 ways: w25q_read() (what littlefs uses), w25q_read() again, and 1-line.
// If they disagree, the read is wrong, not the data.
void cmd_fscan(void)
{
  static uint8_t buf[256], again[256], single[256];
  char msg[128];
  const uint32_t size = w25q_size();
  uint32_t dirty = 0;

  if (size == 0u) { uart_print("flash not initialized\r\n"); return; }
  uart_print("scanning the whole chip (~20 s)...\r\n");

  for (uint32_t base = 0; base < size; base += W25Q_SECTOR_SIZE) {
    for (uint32_t off = 0; off < W25Q_SECTOR_SIZE; off += sizeof buf) {
      const uint32_t addr = base + off;
      if (w25q_read(addr, buf, sizeof buf) != W25Q_OK) { uart_print("read failed\r\n"); return; }

      uint32_t i = 0;
      while (i < sizeof buf && buf[i] == 0xFFu) {
        i++;
      }
      if (i == sizeof buf) {
        continue;   // these 256 bytes are blank, check the next ones
      }

      // the same 256 bytes again, two ways
      memset(again, 0, sizeof again);
      memset(single, 0, sizeof single);
      w25q_read(addr, again, sizeof again);
      w25q_read_single(addr, single, sizeof single);

      snprintf(msg, sizeof msg,
               "block %4lu at 0x%06lX: byte +%3lu = dual %02X, again %02X, 1-line %02X | not-FF bytes: %3lu, %3lu, %3lu\r\n",
               (unsigned long)(base / W25Q_SECTOR_SIZE), (unsigned long)addr, (unsigned long)i,
               buf[i], again[i], single[i],
               (unsigned long)count_not_ff(buf, sizeof buf), (unsigned long)count_not_ff(again, sizeof again),
               (unsigned long)count_not_ff(single, sizeof single));
      uart_print(msg);
      dirty++;
      break;        // one line per block is enough: go to the next block
    }
  }

  snprintf(msg, sizeof msg, "%lu blocks are not blank\r\n", (unsigned long)dirty);
  uart_print(msg);
}

/** Reads a number in decimal or 0x hex into *out. Returns 0, or -1 if s isn't one. */
static int parse_num(const char *s, uint32_t *out)
{
  char *end;
  const unsigned long v = strtoul(s, &end, 0);   // base 0: "4096" and "0x1000" both work
  if (s[0] == '\0' || *end != '\0') {
    return -1;
  }
  *out = (uint32_t)v;
  return 0;
}

/** Formats n bytes (1 to 16) as one xxd line: "00001000: 6865 6c6c ...  hello..." */
static size_t hex_line(char *out, uint32_t addr, const uint8_t *p, uint32_t n)
{
  static const char hex[] = "0123456789abcdef";
  size_t k = (size_t)snprintf(out, 12, "%08lx:", (unsigned long)addr);
  for (uint32_t i = 0; i < 16u; i++) {
    if ((i & 1u) == 0u) {
      out[k++] = ' ';
    }
    out[k++] = (i < n) ? hex[p[i] >> 4] : ' ';     // short last line: pad so the text column lines up
    out[k++] = (i < n) ? hex[p[i] & 0x0Fu] : ' ';
  }
  out[k++] = ' ';
  out[k++] = ' ';
  for (uint32_t i = 0; i < n; i++) {
    out[k++] = (p[i] >= 0x20u && p[i] <= 0x7Eu) ? (char)p[i] : '.';
  }
  out[k++] = '\r';
  out[k++] = '\n';
  out[k] = '\0';
  return k;
}

// "fdump [addr] [len]": prints the raw chip in xxd format, straight from the
// driver (1-line reads, the most reliable mode), so it works even when littlefs
// doesn't. Lines that are all 0xFF are left out. Default: the whole chip.
void cmd_fdump(const char *addr_arg, const char *len_arg)
{
  static uint8_t buf[W25Q_SECTOR_SIZE];
  static char line[96];
  char msg[112];
  const uint32_t size = w25q_size();

  if (size == 0u)      { uart_print("flash not initialized\r\n"); return; }
  if (usb_msc_ready()) { uart_print("usb mode: the laptop owns the flash (usboff first)\r\n"); return; }

  uint32_t start = 0;
  uint32_t len = size;
  if ((addr_arg[0] != '\0' && parse_num(addr_arg, &start) != 0) ||
      (len_arg[0] != '\0' && parse_num(len_arg, &len) != 0) || start >= size || len == 0u) {
    uart_print("usage: fdump [addr] [len]   e.g. fdump, fdump 0x1000 4096 (decimal or 0x hex)\r\n");
    return;
  }
  start &= ~15u;                                   // whole 16-byte lines
  if (len > size - start) {
    len = size - start;
  }
  len = (len + 15u) & ~15u;
  const uint32_t end = start + len;

  snprintf(msg, sizeof msg, "fdump 0x%06lX..0x%06lX (%lu bytes, blank lines skipped)\r\n",
           (unsigned long)start, (unsigned long)(end - 1u), (unsigned long)len);
  uart_print(msg);

  uint32_t printed = 0, blank = 0, failed = 0;
  const uint32_t t0 = HAL_GetTick();
  for (uint32_t pos = start; pos < end; ) {
    // read up to the next 4 KB boundary, then print it line by line
    const uint32_t room = W25Q_SECTOR_SIZE - (pos % W25Q_SECTOR_SIZE);
    const uint32_t n = (end - pos) < room ? (end - pos) : room;
    if (w25q_read_single(pos, buf, n) != W25Q_OK) {
      snprintf(msg, sizeof msg, "# read failed at 0x%06lX (%lu bytes skipped)\r\n",
               (unsigned long)pos, (unsigned long)n);
      uart_print(msg);
      failed++;
    } else {
      for (uint32_t i = 0; i < n; i += 16u) {
        uint32_t ff = 0;
        while (ff < 16u && buf[i + ff] == 0xFFu) {
          ff++;
        }
        if (ff < 16u) {                            // not blank: print it
          hex_line(line, pos + i, &buf[i], 16u);
          uart_print(line);
          printed++;
        } else {
          blank++;
        }
      }
    }
    pos += n;
  }

  snprintf(msg, sizeof msg, "# fdump done: %lu lines printed, %lu blank lines skipped, %lu read errors (%lu ms)\r\n",
           (unsigned long)printed, (unsigned long)blank,
           (unsigned long)failed, (unsigned long)(HAL_GetTick() - t0));
  uart_print(msg);
}

/***************************/
/***** littlefs *****/
/***************************/

// "ls [dir]": lists a folder (the root by default) with the file sizes
void cmd_ls(const char *path, const char *rest)
{
  char msg[96];
  lfs_dir_t dir;
  struct lfs_info info;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (rest[0] != '\0') { uart_print("usage: ls [dir]\r\n"); return; }
  if (path[0] == '\0') {
    path = "/";   // no folder typed: the root
  }

  int err = lfs_dir_open(&lfs, &dir, path);
  if (err == LFS_ERR_NOENT)  { uart_print("no such folder\r\n"); return; }
  if (err == LFS_ERR_NOTDIR) { uart_print("not a folder\r\n"); return; }
  if (err != 0) { lfs_report("open folder", err); return; }

  while ((err = lfs_dir_read(&lfs, &dir, &info)) > 0) {   // > 0 means one entry was read
    if (strcmp(info.name, ".") == 0 || strcmp(info.name, "..") == 0) {
      continue;   // skip the "this dir" and "parent dir" entries
    }
    if (info.type == LFS_TYPE_DIR) {
      snprintf(msg, sizeof msg, "  %.40s/\r\n", info.name);
    } else {
      snprintf(msg, sizeof msg, "  %-20.40s %lu bytes\r\n", info.name, (unsigned long)info.size);
    }
    uart_print(msg);
  }
  lfs_dir_close(&lfs, &dir);
  if (err < 0) { lfs_report("ls", err); return; }

  const lfs_ssize_t used = lfs_fs_size(&lfs);
  if (used < 0) { lfs_report("counting used blocks", (int)used); return; }
  snprintf(msg, sizeof msg, "%ld of %lu blocks used\r\n",
           (long)used, (unsigned long)lfs_cfg.block_count);
  uart_print(msg);
}

// "format": erases the filesystem (all files) and starts a new empty one
void cmd_format(void)
{
  if (lfs_mounted) {
    lfs_unmount(&lfs);
    lfs_mounted = 0;
  }
  if (lfs_app_init() != 0) { uart_print("chip init failed\r\n"); return; }

  int err = lfs_format(&lfs, &lfs_cfg);
  if (err == 0) {
    err = lfs_mount(&lfs, &lfs_cfg);
  }
  lfs_mounted = (err == 0);
  if (lfs_mounted) {
    uart_print("formatted and mounted (run lfsprep to pre-erase the free space)\r\n");
  } else {
    lfs_report("format", err);
  }
}


// "mount": mounts the filesystem already on the chip. Never formats: if there is
// no filesystem it says so and leaves the chip alone ("format" makes a new one).
void cmd_mount(void)
{
  if (lfs_mounted) { uart_print("already mounted\r\n"); return; }

  // init again first: it also forgets the pre-erase map, because the chip may
  // have changed while it was unmounted (usb mode, raw f... tests)
  int err = lfs_app_init();   // the same driver lfs_start() uses
  if (err != 0) { lfs_report("chip init", err); return; }

  err = lfs_mount(&lfs, &lfs_cfg);
  lfs_mounted = (err == 0);
  if (lfs_mounted) {
    uart_print("mounted (run lfsprep before logging)\r\n");
  } else if (err == LFS_ERR_CORRUPT) {
    uart_print("no filesystem on the chip (format makes one)\r\n");
  } else {
    lfs_report("mount", err);
  }
}

// "unmount": lets go of the filesystem. Everything is already on the chip, since
// the lfs commands close their files.
void cmd_unmount(void)
{
  if (!lfs_mounted)     { uart_print("not mounted\r\n"); return; }

  const int err = lfs_unmount(&lfs);
  lfs_mounted = 0;
  if (err != 0) { lfs_report("unmount", err); return; }
  uart_print("unmounted\r\n");
}

// "post": the power-on self-test, on demand (lfs_app.c)
void cmd_post(void)
{
  (void)post_run();
}

// "lfsprep": erases every free block that isn't blank (lfs_app.c, also run at boot)
void cmd_lfsprep(void)
{
  lfs_prepare_cmd();
}

#define RATE_TOTAL  (256u * 1024u)   // bytes written per run
#define RATE_RECORD 64u              // bytes per write call, like one log record
#define RATE_SYNC   4096u            // lfs_file_sync after every this many bytes

// Test data byte at file offset o. Mixing in o >> 8 makes every 256-byte page different,
// so data that lands on the wrong page gets caught too (a plain counter would look right).
static uint8_t rate_byte(uint32_t o)
{
  return (uint8_t)(o ^ (o >> 8));
}

// Prints "<label>: <bytes> bytes in <ms> ms = <x.y> KB/s"
static void print_rate(const char *label, uint32_t bytes, uint32_t ms)
{
  char msg[96];
  if (ms == 0) {
    ms = 1;
  }
  const uint32_t tenths = (uint32_t)(((uint64_t)bytes * 10000u) / ((uint64_t)ms * 1024u));   // KB/s x 10
  snprintf(msg, sizeof msg, "%s: %lu bytes in %lu ms = %lu.%lu KB/s\r\n", label,
           (unsigned long)bytes, (unsigned long)ms, (unsigned long)(tenths / 10u), (unsigned long)(tenths % 10u));
  uart_print(msg);
}

// "lfsstress": appends RATE_TOTAL bytes in RATE_RECORD-byte writes (like a logger), syncing
// every RATE_SYNC bytes, then reads it all back and checks it. Prints the speeds and the
// slowest write and sync. Deletes the file at the end.
void cmd_lfsstress(void)
{
  static uint8_t chunk[256];
  char msg[96];
  uint8_t rec[RATE_RECORD];
  lfs_file_t f;
  uint32_t write_max_ms = 0;
  uint32_t sync_max_ms = 0;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }

  snprintf(msg, sizeof msg, "rate test: %lu bytes in %u-byte writes, sync every %u bytes...\r\n",
           (unsigned long)RATE_TOTAL, RATE_RECORD, RATE_SYNC);
  uart_print(msg);

  /***** write *****/
  int err = lfs_app_open(&f, "rate.bin", LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
  if (err != 0) { lfs_report("open rate.bin", err); return; }

  uint32_t t0 = HAL_GetTick();
  for (uint32_t off = 0; off < RATE_TOTAL && err == 0; off += RATE_RECORD) {
    for (uint32_t i = 0; i < RATE_RECORD; i++) {
      rec[i] = rate_byte(off + i);
    }

    uint32_t t = HAL_GetTick();
    const lfs_ssize_t n = lfs_file_write(&lfs, &f, rec, RATE_RECORD);
    t = HAL_GetTick() - t;
    if (t > write_max_ms) {
      write_max_ms = t;
    }
    if (n < 0) {
      err = (int)n;
      break;
    }

    if ((off + RATE_RECORD) % RATE_SYNC == 0u) {
      t = HAL_GetTick();
      err = lfs_file_sync(&lfs, &f);
      t = HAL_GetTick() - t;
      if (t > sync_max_ms) {
        sync_max_ms = t;
      }
    }
  }
  const int close_err = lfs_app_close(&f);
  if (err == 0) {
    err = close_err;
  }
  const uint32_t write_ms = HAL_GetTick() - t0;
  if (err != 0) {
    lfs_report("rate write", err);
    lfs_remove(&lfs, "rate.bin");
    return;
  }
  print_rate("write", RATE_TOTAL, write_ms);
  snprintf(msg, sizeof msg, "  slowest write %lu ms, slowest sync %lu ms\r\n",
           (unsigned long)write_max_ms, (unsigned long)sync_max_ms);
  uart_print(msg);

  /***** read back and check *****/
  err = lfs_app_open(&f, "rate.bin", LFS_O_RDONLY);
  if (err != 0) { lfs_report("open rate.bin", err); lfs_remove(&lfs, "rate.bin"); return; }

  uint32_t total = 0;
  uint32_t bad = 0;
  uint32_t first_bad = 0;
  lfs_ssize_t n;
  t0 = HAL_GetTick();
  while ((n = lfs_file_read(&lfs, &f, chunk, sizeof chunk)) > 0) {
    for (uint32_t i = 0; i < (uint32_t)n; i++) {
      if (chunk[i] != rate_byte(total + i)) {
        if (bad == 0) {
          first_bad = total + i;
        }
        bad++;
      }
    }
    total += (uint32_t)n;
  }
  const uint32_t read_ms = HAL_GetTick() - t0;
  lfs_app_close(&f);
  lfs_remove(&lfs, "rate.bin");   // free the space again

  if (n < 0) { lfs_report("rate read", (int)n); return; }
  print_rate("read ", total, read_ms);
  if (bad == 0 && total == RATE_TOTAL) {
    uart_print("  data OK\r\n");
  } else {
    snprintf(msg, sizeof msg, "  DATA BAD: read %lu of %lu bytes, %lu wrong, first at %lu\r\n",
             (unsigned long)total, (unsigned long)RATE_TOTAL, (unsigned long)bad, (unsigned long)first_bad);
    uart_print(msg);
  }
}

/***************************/
/***** Files *****/
/***************************/

// "read <file>": prints a file
void cmd_read(const char *file, const char *rest)
{
  static uint8_t buf[256];
  static char out[2 * sizeof buf];   // room for a \r before every \n
  char msg[48];
  lfs_file_t f;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (file[0] == '\0' || rest[0] != '\0') { uart_print("usage: read <file>   (cp copies a file)\r\n"); return; }

  int err = lfs_app_open(&f, file, LFS_O_RDONLY);
  if (err == LFS_ERR_NOENT) { uart_print("no such file\r\n"); return; }
  if (err != 0) { lfs_report("open", err); return; }

  uint32_t total = 0;
  lfs_ssize_t n;
  while ((n = lfs_file_read(&lfs, &f, buf, sizeof buf)) > 0) {
    total += (uint32_t)n;
    // print as is, but turn \n into \r\n so the terminal starts a new line
    size_t k = 0;
    for (lfs_ssize_t i = 0; i < n; i++) {
      if (buf[i] == '\n') {
        out[k++] = '\r';
      }
      out[k++] = (char)buf[i];
    }
    uart_write(out, k);
  }
  lfs_app_close(&f);
  if (n < 0) { lfs_report("read", (int)n); return; }

  snprintf(msg, sizeof msg, "\r\n(%lu bytes)\r\n", (unsigned long)total);
  uart_print(msg);
}

// "cp <src> <dest>": copies a file. dest is replaced if it exists.
void cmd_cp(const char *src, const char *dest)
{
  static uint8_t buf[256];
  char msg[128];
  lfs_file_t in, to;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (src[0] == '\0' || dest[0] == '\0' || strchr(dest, ' ') != NULL) {
    uart_print("usage: cp <src> <dest>\r\n");
    return;
  }
  if (strcmp(src, dest) == 0) { uart_print("src and dest are the same file\r\n"); return; }

  int err = lfs_app_open(&in, src, LFS_O_RDONLY);
  if (err == LFS_ERR_NOENT) { uart_print("no such file\r\n"); return; }
  if (err != 0) { lfs_report("open", err); return; }
  err = lfs_app_open(&to, dest, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
  if (err != 0) { lfs_app_close(&in); lfs_report("open dest", err); return; }

  uint32_t total = 0;
  lfs_ssize_t n;
  while ((n = lfs_file_read(&lfs, &in, buf, sizeof buf)) > 0) {
    const lfs_ssize_t w = lfs_file_write(&lfs, &to, buf, (lfs_size_t)n);
    if (w < 0) {
      n = w;
      break;
    }
    total += (uint32_t)n;
  }
  lfs_app_close(&in);
  err = lfs_app_close(&to);   // close saves dest to flash
  if (n >= 0 && err != 0) {
    n = err;
  }
  if (n < 0) { lfs_report("cp", (int)n); return; }

  snprintf(msg, sizeof msg, "%s -> %s: %lu bytes\r\n", src, dest, (unsigned long)total);
  uart_print(msg);
}

/** Runs when the user answered "yes" to rm */
static void rm_now(const char *file)
{
  char msg[96];
  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }

  const int err = lfs_remove(&lfs, file);
  if (err == LFS_ERR_NOTEMPTY) { uart_print("folder is not empty, rm its files first\r\n"); return; }
  if (err != 0) { lfs_report("rm", err); return; }

  snprintf(msg, sizeof msg, "deleted %s (lfsprep pre-erases the freed space)\r\n", file);
  uart_print(msg);
}

// "rm <file>": deletes a file (or an empty folder) after the user types "yes"
void cmd_rm(const char *file, const char *rest)
{
  char question[128];
  struct lfs_info info;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (file[0] == '\0' || rest[0] != '\0') { uart_print("usage: rm <file>\r\n"); return; }

  const int err = lfs_stat(&lfs, file, &info);
  if (err == LFS_ERR_NOENT) { uart_print("no such file\r\n"); return; }
  if (err != 0) { lfs_report("rm", err); return; }

  if (info.type == LFS_TYPE_DIR) {
    snprintf(question, sizeof question, "delete folder %s?", file);
  } else {
    snprintf(question, sizeof question, "delete %s (%lu bytes)?", file, (unsigned long)info.size);
  }
  console_confirm(question, rm_now, file);   // the next line typed decides
}

// "write <file> <text>": replaces the file with the text and a newline
void cmd_write(const char *file, const char *text)
{
  char msg[96];
  lfs_file_t f;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (file[0] == '\0' || text[0] == '\0') { uart_print("usage: write <file> <text>\r\n"); return; }

  int err = lfs_app_open(&f, file, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
  if (err != 0) { lfs_report("open", err); return; }
  const size_t len = strlen(text);
  lfs_ssize_t n = lfs_file_write(&lfs, &f, text, (lfs_size_t)len);
  if (n >= 0) {
    n = lfs_file_write(&lfs, &f, "\n", 1);
  }
  err = lfs_app_close(&f);   // close saves it to flash
  if (n < 0) {
    err = (int)n;
  }
  if (err != 0) { lfs_report("write", err); return; }

  snprintf(msg, sizeof msg, "wrote %lu bytes to %s\r\n", (unsigned long)(len + 1u), file);
  uart_print(msg);
}

// "mkdir <dir>": creates a folder (its parent must exist)
void cmd_mkdir(const char *dir, const char *rest)
{
  char msg[96];

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (dir[0] == '\0' || rest[0] != '\0') { uart_print("usage: mkdir <dir>\r\n"); return; }

  const int err = lfs_mkdir(&lfs, dir);
  if (err == LFS_ERR_EXIST) { uart_print("already exists\r\n"); return; }
  if (err == LFS_ERR_NOENT) { uart_print("parent folder doesn't exist\r\n"); return; }
  if (err != 0) { lfs_report("mkdir", err); return; }

  snprintf(msg, sizeof msg, "created %s/\r\n", dir);
  uart_print(msg);
}

// "mv <src> <dest>": renames or moves a file or folder. No data is copied.
// An existing dest file is replaced; an existing dest folder must be empty.
void cmd_mv(const char *src, const char *dest)
{
  char msg[128];

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (src[0] == '\0' || dest[0] == '\0' || strchr(dest, ' ') != NULL) {
    uart_print("usage: mv <src> <dest>\r\n");
    return;
  }

  const int err = lfs_rename(&lfs, src, dest);
  if (err == LFS_ERR_NOENT)    { uart_print("no such file, or dest's folder doesn't exist\r\n"); return; }
  if (err == LFS_ERR_NOTEMPTY) { uart_print("dest is a folder that isn't empty\r\n"); return; }
  if (err == LFS_ERR_ISDIR || err == LFS_ERR_NOTDIR) { uart_print("can't replace a file with a folder or the other way round\r\n"); return; }
  if (err != 0) { lfs_report("mv", err); return; }

  snprintf(msg, sizeof msg, "%s -> %s\r\n", src, dest);
  uart_print(msg);
}

#define XXD_DEFAULT_LEN 256u   // bytes shown when no length is typed

// "xxd <file> [len]": prints the first len bytes of a file in xxd format
void cmd_xxd(const char *file, const char *len_arg)
{
  static uint8_t buf[256];
  static char line[96];
  char msg[64];
  lfs_file_t f;
  uint32_t len = XXD_DEFAULT_LEN;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  if (file[0] == '\0' || (len_arg[0] != '\0' && parse_num(len_arg, &len) != 0)) {
    uart_print("usage: xxd <file> [len]   (len: decimal or 0x hex, default 256)\r\n");
    return;
  }

  int err = lfs_app_open(&f, file, LFS_O_RDONLY);
  if (err == LFS_ERR_NOENT) { uart_print("no such file\r\n"); return; }
  if (err != 0) { lfs_report("open", err); return; }

  const lfs_soff_t size = lfs_file_size(&lfs, &f);
  uint32_t pos = 0;
  lfs_ssize_t n = 0;
  while (pos < len) {
    const uint32_t want = (len - pos) < sizeof buf ? (len - pos) : (uint32_t)sizeof buf;
    n = lfs_file_read(&lfs, &f, buf, want);
    if (n <= 0) {
      break;   // end of the file, or an error
    }
    for (uint32_t i = 0; i < (uint32_t)n; i += 16u) {
      const uint32_t k = ((uint32_t)n - i) < 16u ? ((uint32_t)n - i) : 16u;
      hex_line(line, pos + i, &buf[i], k);
      uart_print(line);
    }
    pos += (uint32_t)n;
  }
  lfs_app_close(&f);
  if (n < 0) { lfs_report("read", (int)n); return; }

  snprintf(msg, sizeof msg, "(%lu of %ld bytes)\r\n", (unsigned long)pos, (long)size);
  uart_print(msg);
}

/** Runs when the user answered "yes" to ferase */
static void ferase_now(const char *unused)
{
  (void)unused;
  char msg[96];

  if (usb_msc_ready()) { uart_print("usb mode is on: type usboff first\r\n"); return; }
  if (lfs_mounted) {
    lfs_unmount(&lfs);   // the filesystem is about to disappear
    lfs_mounted = 0;
  }

  uart_print("erasing the whole chip (typ 40 s, up to 200 s)...\r\n");
  const uint32_t t0 = HAL_GetTick();
  const w25q_err_t err = w25q_erase_chip();
  const uint32_t ms = HAL_GetTick() - t0;

  if (err != W25Q_OK) {
    snprintf(msg, sizeof msg, "chip erase failed (error %d) after %lu ms\r\n", (int)err, (unsigned long)ms);
  } else {
    snprintf(msg, sizeof msg, "chip erased in %lu ms: type format to make a new filesystem\r\n", (unsigned long)ms);
  }
  uart_print(msg);
}

// "ferase": erases every byte of the chip (all files, the filesystem itself) after the user types "yes"
void cmd_ferase(void)
{
  console_confirm("erase the WHOLE chip (all files, no filesystem after)?", ferase_now, "");
}

#define CSV_FILE   "data.csv"
#define CSV_FLOATS 50u

/** Reads a whole positive number from s. 0 if s isn't one. */
static uint32_t parse_uint(const char *s)
{
  char *end;
  const unsigned long v = strtoul(s, &end, 10);
  return (s[0] != '\0' && *end == '\0') ? (uint32_t)v : 0u;
}

/** Writes v with 2 decimals ("-123.45") into out, returns the length.
 * Done by hand: printf with %f prints nothing with newlib-nano, and is slow. */
static size_t fmt_float(char *out, float v)
{
  char *p = out;
  if (v < 0.0f) {
    *p++ = '-';
    v = -v;
  }
  const uint32_t cents = (uint32_t)(v * 100.0f + 0.5f);   // fine up to about 42 million
  uint32_t whole = cents / 100u;
  char digits[10];
  int n = 0;
  do {
    digits[n++] = (char)('0' + whole % 10u);
    whole /= 10u;
  } while (whole > 0u);
  while (n > 0) {
    *p++ = digits[--n];
  }
  *p++ = '.';
  *p++ = (char)('0' + (cents % 100u) / 10u);
  *p++ = (char)('0' + cents % 10u);
  return (size_t)(p - out);
}

// "logcsv <logfreq> <time>": appends a line of 50 floats to data.csv, logfreq
// times a second for time seconds. The floats count up: line k holds
// 50k, 50k+1, ..., 50k+49. Synced once a second, like the flight logger.
// If a flash write is slow, the lines that came due meanwhile are written
// right after it, so no line is skipped ("max late" shows how far behind it got).
void cmd_logcsv(const char *freq_arg, const char *time_arg)
{
  static char line[CSV_FLOATS * 12u + 2u];
  char msg[128];
  lfs_file_t f;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  const uint32_t freq = parse_uint(freq_arg);
  const uint32_t secs = parse_uint(time_arg);
  if (freq == 0u || freq > 2000u || secs == 0u || secs > 3600u) {
    uart_print("usage: logcsv <logfreq 1-2000 Hz> <time 1-3600 s>\r\n");
    return;
  }

  int err = lfs_app_open(&f, CSV_FILE, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND);
  if (err != 0) { lfs_report("open " CSV_FILE, err); return; }

  snprintf(msg, sizeof msg, "logging %lu lines (%lu Hz for %lu s) to " CSV_FILE "...\r\n",
           (unsigned long)(freq * secs), (unsigned long)freq, (unsigned long)secs);
  uart_print(msg);

  const uint32_t rows = freq * secs;
  const uint32_t t0 = HAL_GetTick();
  uint32_t last_sync = t0;
  uint32_t late_max = 0;
  uint32_t late_last = 0;       // how late the last line was: > 0 means it never caught up
  uint32_t write_max = 0;       // slowest lfs_file_write, ms
  uint32_t sync_max = 0;        // slowest lfs_file_sync, ms
  uint32_t bytes = 0;
  lfs_ssize_t n = 0;

  for (uint32_t k = 0; k < rows; k++) {
    // line k is due k/freq seconds after the start
    const uint32_t due = t0 + (uint32_t)(((uint64_t)k * 1000u) / freq);
    while ((int32_t)(HAL_GetTick() - due) < 0) {
      vTaskDelay(1);
    }
    const uint32_t late = HAL_GetTick() - due;
    if (late > late_max) {
      late_max = late;
    }
    late_last = late;

    // 50 floats counting up, comma separated, one line
    size_t len = 0;
    for (uint32_t i = 0; i < CSV_FLOATS; i++) {
      if (i > 0u) {
        line[len++] = ',';
      }
      len += fmt_float(&line[len], (float)(k * CSV_FLOATS + i));
    }
    line[len++] = '\n';

    uint32_t t = HAL_GetTick();
    n = lfs_file_write(&lfs, &f, line, (lfs_size_t)len);
    t = HAL_GetTick() - t;
    if (t > write_max) {
      write_max = t;
    }
    if (n < 0) {
      break;
    }
    bytes += (uint32_t)len;

    if (HAL_GetTick() - last_sync >= 1000u) {
      t = HAL_GetTick();
      err = lfs_file_sync(&lfs, &f);   // a power cut now loses at most the last second
      t = HAL_GetTick() - t;
      if (t > sync_max) {
        sync_max = t;
      }
      if (err != 0) {
        n = err;
        break;
      }
      last_sync = HAL_GetTick();
    }
  }
  const uint32_t ms = HAL_GetTick() - t0;
  err = lfs_app_close(&f);
  if (n < 0) {
    err = (int)n;
  }
  if (err == LFS_ERR_NOSPC) { uart_print("chip full, stopped\r\n"); }
  if (err != 0) { lfs_report("logcsv", err); return; }

  const uint32_t period = 1000u / freq;
  snprintf(msg, sizeof msg, "wrote %lu bytes in %lu ms (%lu KB/s), slowest write %lu ms, slowest sync %lu ms\r\n",
           (unsigned long)bytes, (unsigned long)ms, (unsigned long)(bytes / (ms ? ms : 1u)),
           (unsigned long)write_max, (unsigned long)sync_max);
  uart_print(msg);
  if (late_last > period) {
    snprintf(msg, sizeof msg, "fell behind: the last line was %lu ms late, the flash is too slow for %lu Hz\r\n",
             (unsigned long)late_last, (unsigned long)freq);
  } else if (late_max > period) {
    snprintf(msg, sizeof msg, "kept up, but one slow write delayed lines by up to %lu ms (none skipped)\r\n",
             (unsigned long)late_max);
  } else {
    snprintf(msg, sizeof msg, "kept up, every line on time (max late %lu ms)\r\n", (unsigned long)late_max);
  }
  uart_print(msg);
}

/***************************/
/***** Binary logging *****/
/***************************/
/*
 * "logbin <logfreq> <time>": the 300 Hz logger.
 *
 *   sampler task (high priority)     console task (this command)        flash
 *   take_sample() ──► ring[80] ──► lfs_file_write in big chunks ──► data.bin
 *    (never waits)     16 KB          + lfs_file_sync once a second
 *
 * The sampler only copies records into RAM. A slow flash write (an erase, the
 * copy after a sync) only fills the ring for a moment: the sampler has a higher
 * priority, so it keeps running while the console task waits on the flash. The
 * ring only overflows if the flash is slower ON AVERAGE than the data rate
 * (204 B x logfreq): then samples are dropped and counted.
 *
 * The sampler wakes on every 1 ms FreeRTOS tick and takes every sample that is
 * due by then (sample k is due at k / logfreq s). The average rate is exact; at
 * 400 Hz the samples come in groups of 0 or 1 per tick, above 1 kHz several.
 * (The bench version used TIM6; on this project TIM6 is the HAL time base.)
 */

#define BIN_FILE   "data.bin"
#define BIN_FLOATS 50u
#define RING_RECS  80u            // 80 x 204 B = 16 KB

/** One sample in data.bin (little endian, no padding). seq restarts at 0 on every
 * logbin, so a reader can split runs, spot dropped samples, and get the time:
 * t = seq / logfreq. */
typedef struct {
  uint32_t seq;
  float    data[BIN_FLOATS];
} bin_rec_t;
_Static_assert(sizeof(bin_rec_t) == 204u, "bin_rec_t must have no padding");

static bin_rec_t ring[RING_RECS];
static volatile uint32_t ring_head;   // records put in   (only the sampler changes it)
static volatile uint32_t ring_tail;   // records written  (only the console task changes it)
static volatile uint32_t log_seq;     // samples taken so far, kept or dropped
static volatile uint32_t log_target;  // stop after this many samples
static volatile uint32_t log_lost;    // dropped because the ring was full
static volatile uint32_t log_freq;    // samples per second
static volatile uint8_t  log_on;

#define SAMPLER_STACK_SIZE 256u
#define SAMPLER_PRIORITY   (tskIDLE_PRIORITY + 3u)   // above the console task

static StaticTask_t sampler_tcb;
static StackType_t  sampler_stack[SAMPLER_STACK_SIZE];
static TaskHandle_t sampler_handle;

/** Puts one sample into the ring, or counts it as lost when the ring is full */
static void take_sample(void)
{
  const uint32_t seq = log_seq;
  log_seq = seq + 1u;                 // counted even when dropped, so the file shows the gap
  const uint32_t h = ring_head;
  if (h - ring_tail >= RING_RECS) {
    log_lost = log_lost + 1u;         // the flash fell 16 KB behind: drop this sample
    return;
  }
  bin_rec_t *r = &ring[h % RING_RECS];
  r->seq = seq;
  for (uint32_t i = 0; i < BIN_FLOATS; i++) {
    r->data[i] = (float)(seq * BIN_FLOATS + i);   // fake data: put your sensor values here
  }
  __DMB();                            // the record is complete before head says it's there
  ring_head = h + 1u;
}

/** Waits for cmd_logbin, then takes log_target samples at log_freq on the tick */
static void sampler_task(void *params)
{
  UNUSED(params);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);    // cmd_logbin starts a run
    const TickType_t t0 = xTaskGetTickCount();
    TickType_t wake = t0;
    while (log_on && log_seq < log_target) {
      // samples due by now: every sample k with k / logfreq <= elapsed time
      const uint64_t elapsed_ms = ((uint64_t)(xTaskGetTickCount() - t0) * 1000u) / configTICK_RATE_HZ;
      uint64_t due = (elapsed_ms * log_freq) / 1000u + 1u;
      if (due > log_target) {
        due = log_target;
      }
      while (log_seq < due) {
        take_sample();
      }
      vTaskDelayUntil(&wake, 1);
    }
  }
}

void cmd_logbin(const char *freq_arg, const char *time_arg)
{
  char msg[160];
  lfs_file_t f;

  if (!lfs_mounted) { uart_print("lfs not mounted\r\n"); return; }
  const uint32_t freq = parse_uint(freq_arg);
  const uint32_t secs = parse_uint(time_arg);
  if (freq == 0u || freq > 2000u || secs == 0u || secs > 3600u) {
    uart_print("usage: logbin <logfreq 1-2000 Hz> <time 1-3600 s>\r\n");
    return;
  }

  int err = lfs_app_open(&f, BIN_FILE, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND);
  if (err != 0) { lfs_report("open " BIN_FILE, err); return; }

  if (sampler_handle == NULL) {
    sampler_handle = xTaskCreateStatic(sampler_task, "Sampler", SAMPLER_STACK_SIZE, NULL,
                                       SAMPLER_PRIORITY, sampler_stack, &sampler_tcb);
  }

  snprintf(msg, sizeof msg, "logging %lu samples at %lu Hz (%lu B/s) to " BIN_FILE "...\r\n",
           (unsigned long)(freq * secs), (unsigned long)freq,
           (unsigned long)(freq * sizeof(bin_rec_t)));
  uart_print(msg);

  ring_head = 0; ring_tail = 0; log_seq = 0; log_lost = 0;
  log_target = freq * secs;
  log_freq = freq;
  uint32_t ring_max = 0, write_max = 0, sync_max = 0, written = 0;
  lfs_ssize_t n = 0;

  log_on = 1;
  xTaskNotifyGive(sampler_handle);    // start sampling
  const uint32_t t0 = HAL_GetTick();
  uint32_t last_sync = t0;
  uint32_t last_seen = 0, last_change = t0;

  // Main loop: write whatever is in the ring, until every sample is taken and written
  while (log_seq < log_target || ring_tail != ring_head) {
    const uint32_t head = ring_head;
    const uint32_t tail = ring_tail;
    const uint32_t waiting = head - tail;
    if (waiting > ring_max) {
      ring_max = waiting;
    }

    if (waiting == 0u) {
      vTaskDelay(1);                  // nothing to write yet: let the other tasks run
    } else {
      // as many records as possible in one write: up to the end of the ring
      const uint32_t start = tail % RING_RECS;
      const uint32_t count = waiting < RING_RECS - start ? waiting : RING_RECS - start;
      uint32_t t = HAL_GetTick();
      n = lfs_file_write(&lfs, &f, &ring[start], (lfs_size_t)(count * sizeof(bin_rec_t)));
      t = HAL_GetTick() - t;
      if (t > write_max) {
        write_max = t;
      }
      if (n < 0) {
        break;
      }
      __DMB();                        // done reading those slots before the sampler reuses them
      ring_tail = tail + count;
      written += count;
    }

    if (HAL_GetTick() - last_sync >= 1000u) {
      uint32_t t = HAL_GetTick();
      err = lfs_file_sync(&lfs, &f);  // a power cut now loses at most the last second
      t = HAL_GetTick() - t;
      if (t > sync_max) {
        sync_max = t;
      }
      if (err != 0) {
        n = err;
        break;
      }
      last_sync = HAL_GetTick();
    }

    // The sampler must be running: no new sample for 2 s means it isn't
    if (log_seq != last_seen) {
      last_seen = log_seq;
      last_change = HAL_GetTick();
    } else if (log_seq < log_target && HAL_GetTick() - last_change > 2000u) {
      uart_print("no samples: the sampler task is not running\r\n");
      break;
    }
  }
  log_on = 0;                         // the sampler stops at its next tick
  const uint32_t ms = HAL_GetTick() - t0;

  err = lfs_app_close(&f);     // close = final sync
  if (n < 0) {
    err = (int)n;
  }
  if (err == LFS_ERR_NOSPC) { uart_print("chip full, stopped\r\n"); }
  if (err != 0) { lfs_report("logbin", err); return; }

  snprintf(msg, sizeof msg, "%lu samples, %lu written, %lu lost, buffer peak %lu of %u records\r\n",
           (unsigned long)log_seq, (unsigned long)written, (unsigned long)log_lost,
           (unsigned long)ring_max, (unsigned)RING_RECS);
  uart_print(msg);
  snprintf(msg, sizeof msg, "%lu bytes in %lu ms, slowest write %lu ms, slowest sync %lu ms\r\n",
           (unsigned long)(written * sizeof(bin_rec_t)), (unsigned long)ms,
           (unsigned long)write_max, (unsigned long)sync_max);
  uart_print(msg);
  if (log_lost > 0u) {
    uart_print("samples were lost: the flash is slower than the data rate (lower the OCTOSPI prescaler, run lfsprep)\r\n");
  }
}

/***************************/
/***** Console *****/
/***************************/

// "logstat": the logger's state, log.bin's size and the room left on the flash
void cmd_logstat(void)
{
  char msg[112];
  logger_status_t s;
  logger_status(&s);

  const char *state = s.stopped ? "stopped (write error or flash nearly full; exit restarts it)"
                    : s.paused  ? "paused (console open)"
                    : s.is_open ? "logging"
                    :             "waiting for littlefs";
  snprintf(msg, sizeof msg, "logger:   %s\r\n", state);
  uart_print(msg);
  snprintf(msg, sizeof msg, "session:  %lu bytes written since " LOGGER_FILE " was last opened\r\n",
           (unsigned long)s.bytes_written);
  uart_print(msg);
  snprintf(msg, sizeof msg, "buffer:   %lu bytes queued, %lu writes dropped (buffer full)\r\n",
           (unsigned long)s.queued, (unsigned long)s.dropped);
  uart_print(msg);

  if (!lfs_mounted) { uart_print("lfs not mounted: no file or space info\r\n"); return; }

  struct lfs_info info;
  const int err = lfs_stat(&lfs, LOGGER_FILE, &info);
  if (err == 0) {
    snprintf(msg, sizeof msg, LOGGER_FILE ":  %lu bytes\r\n", (unsigned long)info.size);
  } else {
    snprintf(msg, sizeof msg, LOGGER_FILE ":  not created yet\r\n");
  }
  uart_print(msg);

  const lfs_ssize_t used = lfs_fs_size(&lfs);
  if (used < 0) { lfs_report("counting used blocks", (int)used); return; }
  const uint32_t free_blocks = (uint32_t)lfs_cfg.block_count - (uint32_t)used;
  const uint32_t room = (free_blocks > LOGGER_RESERVE_BLOCKS) ? free_blocks - LOGGER_RESERVE_BLOCKS : 0u;
  snprintf(msg, sizeof msg, "flash:    %ld of %lu blocks used, room to log ~%lu KB\r\n",
           (long)used, (unsigned long)lfs_cfg.block_count, (unsigned long)room * (lfs_cfg.block_size / 1024u));
  uart_print(msg);
}

// "fhelp": lists every command (the tables are in console.c)
void cmd_fhelp(void)
{
  console_print_help();
}

// "exit": closes the console and goes back to logging
void cmd_exit(void)
{
  console_exit();
}