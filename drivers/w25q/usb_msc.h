/**
 * @file    usb_msc.h
 * @brief   The W25Q as a USB drive (Mass Storage Class), read and write.
 *
 * The laptop sees a 16 MB disk with 512 B sectors that holds the raw littlefs
 * blocks. Operating systems cannot mount littlefs on their own, so the laptop
 * side uses tools/fusb.py (littlefs-python) or littlefs-fuse.
 *
 * @par Ownership
 *   The board and the laptop must never use the flash at the same time:
 *   - "usbon":  the board unmounts littlefs, then calls usb_msc_set_ready(1),
 *     which takes the OCTOSPI bus mutex (w25q_hold()) and keeps it.
 *   - "usboff": usb_msc_set_ready(0) gives the mutex back (w25q_release()),
 *     then the board mounts littlefs again.
 *   Both calls must come from the same task: a FreeRTOS mutex can only be
 *   given back by the task that took it. While not ready, the laptop sees a
 *   drive with no medium (like an empty card reader), and every read or write
 *   is refused. While ready, other tasks get W25Q_ERR_BUSY from the driver.
 *
 * @par Integration
 *   The CubeMX-generated USB_DEVICE/App/usbd_storage_if.c calls these functions
 *   from its STORAGE_*_HS callbacks, i.e. from the USB interrupt. See README.md.
 */

#ifndef USB_MSC_H
#define USB_MSC_H

#include <stdint.h>

#include "w25q.h"   // W25Q_SECTOR_SIZE

/** Sector size the laptop sees, in bytes. */
#define USB_MSC_BLOCK_SIZE 512u

/**
 * @brief  Whether the laptop may use the flash.
 * @return 1 while in usb mode (after usb_msc_set_ready(1)), else 0.
 * @note   Call from STORAGE_IsReady_HS: 0 makes the laptop see "no medium".
 */
int usb_msc_ready(void);

/**
 * @brief  Size of the drive.
 * @return Number of 512 B sectors (32768 for a 16 MB chip), 0 if the chip is not initialized.
 */
uint32_t usb_msc_block_count(void);

/**
 * @brief  Reads sectors for the laptop.
 * @param[out] buf  Destination, blk_len x 512 bytes.
 * @param  blk_addr First sector.
 * @param  blk_len  Number of sectors.
 * @return 0 on success, -1 if not in usb mode, out of range, or the read failed.
 */
int usb_msc_read(uint8_t *buf, uint32_t blk_addr, uint16_t blk_len);

/**
 * @brief  Writes sectors from the laptop, with disk semantics (any data, any place).
 *
 * Flash can only clear bits and only erases whole 4 KB sectors, so each 4 KB
 * sector touched is handled on its own: if the new data only clears bits it is
 * programmed directly; otherwise the rest of the sector is read, the sector is
 * erased, and everything is programmed back. Unchanged data is skipped.
 *
 * @param  buf      Source, blk_len x 512 bytes.
 * @param  blk_addr First sector.
 * @param  blk_len  Number of sectors.
 * @return 0 on success, -1 if not in usb mode, out of range, or a flash operation failed.
 * @note   Finished before it returns: nothing waits in RAM if the cable is pulled.
 *         Not read back on the board; tools/fusb.py checks every block it writes.
 */
int usb_msc_write(const uint8_t *buf, uint32_t blk_addr, uint16_t blk_len);

/**
 * @brief  Gives the flash to the laptop, or takes it back.
 * @param  on  1: takes the bus (w25q_hold()), then the laptop may use the flash.
 *             The board must have unmounted littlefs first.
 *             0: every USB access is refused from now on, then the bus is given back.
 * @return 0 on success (or nothing to change), -1 if the bus could not be
 *         taken (not initialized, called from an interrupt) or given back
 *         (called from a different task than the "on" call).
 * @note   Call from a task. Used by the "usbon" / "usboff" console commands
 *         (core/src/console/cmd.c).
 */
int usb_msc_set_ready(int on);

#endif /* USB_MSC_H */
