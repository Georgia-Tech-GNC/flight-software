/**
 * @file    usb_msc.c
 * @brief   The W25Q as a USB drive. See usb_msc.h.
 *
 * The laptop writes 512 B sectors and expects to overwrite them like on any
 * disk, but flash can only turn 1 bits into 0 bits, and only erases whole 4 KB
 * sectors. So every write checks the bytes already there:
 *   - new data only clears bits (e.g. writing into a blank area): program it directly
 *   - otherwise: read the rest of the 4 KB sector, erase it, program it all back
 * Every write is finished before usb_msc_write returns, so nothing waits in RAM
 * when the cable comes out.
 *
 * These run in the USB interrupt, which can't wait for the OCTOSPI mutex. So
 * usb_msc_set_ready(1) takes the bus with w25q_hold() in the console task, and
 * everything here uses the *_held functions until usb_msc_set_ready(0).
 */

#include "usb_msc.h"

#include <string.h>

#include "w25q.h"

#if W25Q_AVAILABLE

static volatile uint8_t usb_active;     // 1 = the laptop owns the flash
static uint8_t sector_buf[W25Q_SECTOR_SIZE];

int usb_msc_ready(void)
{
  return usb_active;
}

uint32_t usb_msc_block_count(void)
{
  return w25q_size() / USB_MSC_BLOCK_SIZE;
}

/** [blk_addr, blk_addr + blk_len) is inside the chip */
static int in_range(uint32_t blk_addr, uint16_t blk_len)
{
  const uint32_t n = usb_msc_block_count();
  return blk_len > 0u && blk_addr < n && blk_len <= n - blk_addr;
}

int usb_msc_read(uint8_t *buf, uint32_t blk_addr, uint16_t blk_len)
{
  if (!usb_active || !in_range(blk_addr, blk_len)) {
    return -1;
  }
  return w25q_read_held(blk_addr * USB_MSC_BLOCK_SIZE, buf, (size_t)blk_len * USB_MSC_BLOCK_SIZE) == W25Q_OK ? 0 : -1;
}

/** Programs [addr, addr + len) page by page, skips pages that are all 0xFF */
static int program(uint32_t addr, const uint8_t *src, uint32_t len)
{
  while (len > 0u) {
    const uint32_t room  = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);
    const uint32_t chunk = len < room ? len : room;
    uint32_t i = 0;
    while (i < chunk && src[i] == 0xFFu) {
      i++;
    }
    if (i < chunk && w25q_program_page_held(addr, src, chunk) != W25Q_OK) {
      return -1;
    }
    addr += chunk;
    src  += chunk;
    len  -= chunk;
  }
  return 0;
}

/** Writes src to [addr, addr + len), which must stay inside one 4 KB sector */
static int write_in_sector(uint32_t addr, const uint8_t *src, uint32_t len)
{
  const uint32_t base = addr - (addr % W25Q_SECTOR_SIZE);
  const uint32_t off  = addr - base;
  uint8_t *old = &sector_buf[off];

  // what's there now
  if (w25q_read_held(addr, old, len) != W25Q_OK) {
    return -1;
  }
  if (memcmp(old, src, len) == 0) {
    return 0;                                   // same data: nothing to do
  }

  // programming alone works only if no bit has to go from 0 to 1
  int need_erase = 0;
  for (uint32_t i = 0; i < len; i++) {
    if ((old[i] & src[i]) != src[i]) {
      need_erase = 1;
      break;
    }
  }
  if (!need_erase) {
    return program(addr, src, len);
  }

  // read-modify-write
  if (off > 0u && w25q_read_held(base, sector_buf, off) != W25Q_OK) {
    return -1;
  }
  const uint32_t end = off + len;
  if (end < W25Q_SECTOR_SIZE &&
      w25q_read_held(base + end, &sector_buf[end], W25Q_SECTOR_SIZE - end) != W25Q_OK) {
    return -1;
  }
  memcpy(old, src, len);
  if (w25q_erase_sector_held(base) != W25Q_OK) {
    return -1;
  }
  return program(base, sector_buf, W25Q_SECTOR_SIZE);
}

int usb_msc_write(const uint8_t *buf, uint32_t blk_addr, uint16_t blk_len)
{
  if (!usb_active || !in_range(blk_addr, blk_len)) {
    return -1;
  }
  uint32_t addr = blk_addr * USB_MSC_BLOCK_SIZE;
  uint32_t len  = (uint32_t)blk_len * USB_MSC_BLOCK_SIZE;

  // Split at 4 KB sector boundaries
  while (len > 0u) {
    const uint32_t room  = W25Q_SECTOR_SIZE - (addr % W25Q_SECTOR_SIZE);
    const uint32_t chunk = len < room ? len : room;
    if (write_in_sector(addr, buf, chunk) != 0) {
      return -1;
    }
    addr += chunk;
    buf  += chunk;
    len  -= chunk;
  }
  return 0;
}

int usb_msc_set_ready(int on)
{
  if (on) {
    if (usb_active) {
      return 0;
    }
    if (w25q_hold() != W25Q_OK) {   // bus first, then let the interrupt in
      return -1;
    }
    usb_active = 1u;
    return 0;
  }

  if (!usb_active) {
    return 0;
  }
  usb_active = 0u;                  // interrupt out first, then give the bus back
  if (w25q_release() != W25Q_OK) {  // must be the task that called usb_msc_set_ready(1)
    return -1;
  }
  return 0;
}

#endif /* W25Q_AVAILABLE */
