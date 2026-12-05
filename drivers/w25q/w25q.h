/**
 * @file    w25q.h
 * @brief   Low-level driver for Winbond W25Q serial NOR flash on the STM32 OCTOSPI
 *          peripheral (quad SPI mode).
 *
 * The driver talks to the chip directly and blocks until each operation is done:
 * reads return when the data is in the caller's buffer, programs and erases
 * return when the chip reports it is no longer busy.
 *
 * @par Memory organization (W25Q128JV, the flight computer's chip)
 *   - 16 MB = 4096 sectors of 4 KB = 65536 pages of 256 B.
 *   - Programming can only change bits from 1 to 0. Only an erase (one whole
 *     4 KB sector, or the whole chip) sets bits back to 1 (0xFF).
 *   - A page program must stay inside one 256 B page; the chip wraps around
 *     inside the page instead of moving on to the next one.
 *
 * @par Bus modes (instruction-address-data lines)
 *   | Function                     | Command | Lines   |
 *   |------------------------------|---------|---------|
 *   | status, ID, write enable     | 05/35/9F/06 | 1-0-1 / 1-0-0 |
 *   | sector erase                 | 0x20    | 1-1-0   |
 *   | w25q_read() (dual output)    | 0x3B    | 1-1-2   |
 *   | w25q_read_single()           | 0x0B    | 1-1-1   |
 *   | w25q_program_page() (quad)   | 0x32    | 1-1-4   |
 *   | w25q_program_page_single()   | 0x02    | 1-1-1   |
 *
 * @par Thread and interrupt safety
 *   Every function except the *_held ones takes the OCTOSPI bus mutex
 *   (WITH_OSPI(w25q, ...) from port.h) for the whole operation, so tasks can
 *   call them at the same time. They must be called from a task with the
 *   scheduler running: from an interrupt or before vTaskStartScheduler() they
 *   return W25Q_ERR_CONTEXT instead of blocking.
 *
 *   An interrupt (the USB drive) can't wait for a mutex, so a task takes the
 *   bus for it first with w25q_hold() and gives it back with w25q_release().
 *   In between only w25q_read_held(), w25q_program_page_held() and
 *   w25q_erase_sector_held() work (from any context); every other function
 *   returns W25Q_ERR_BUSY.
 *
 *   The mutex only keeps commands from mixing on the bus. It does not make raw
 *   programs/erases safe next to a mounted littlefs: those still overwrite its
 *   blocks. littlefs itself is protected by its own lock (w25q_lfs.h).
 *
 * @par Requirements
 *   OCTOSPI enabled in CubeMX in quad mode with hardware chip select (NCS), and
 *   a w25q device on its bus in platform.yaml:
 *   @code
 *   ospi:
 *     - hal_ospi_id: hospi1
 *       devices:
 *         w25q: {}
 *   @endcode
 *   which codegen turns into BUS_OSPI_DEVICE_w25q, bus_ospi_lock() and
 *   WITH_OSPI in port.h. 24-bit addressing (chips up to 16 MB).
 */

#ifndef W25Q_H
#define W25Q_H

#include <stddef.h>
#include <stdint.h>

#include "port.h"   // main.h (HAL), BUS_OSPI_DEVICE_w25q and WITH_OSPI from platform.yaml

/****************************************/
/***** Status registers *****/
/****************************************/

/**
 * @brief Flash Chip Status Register 1
 * 
 * @note  Mapped to W25Q Flash Chip Status Registers
 *        - Holds 1 8-bit register accessible as a bit-field for individual status bits
 *        - These are only for decoding a value that was JUST read from the chip.
 */
typedef union {
    struct {
        /* BUSY Bit: Erase/Write In Progress - Read Only 
        set to a 1 state when the device is executing a Page Program, Erase or Write operation
        cleared to a 0 state when the device is ready for a new command
        During this time the device will ignore further instructions except for the Read Status Register and Erase/Program Suspend instruction
        */
        uint8_t BUSY : 1;
        /* WEL Bit: Write Enable Latch - Read Only
        set to 1 after executing a Write Enable Instruction
        cleared to 0 when the device is write disabled
        */
        uint8_t WEL : 1;
        /* Block Protect Bits: Provide partial or total write protection */
        uint8_t BP : 3;
        /* Top/Bottom Block Protect Bit: BP bits protect from top or bottom of the array */
        uint8_t TB : 1;
        /* Sector/Block Protect Bit: Selects the protection granularity */
        uint8_t SEC: 1;
        /* Status Register Protect Bits: control the method of write protection*/
        uint8_t SRP0 : 1;
    } bits;
    uint8_t value;
} w25q_sr1_t;
_Static_assert(sizeof(w25q_sr1_t) == 1, "SR1 must be one byte");
/**
 * @brief Flash Chip Status Register 2
 * 
 * @note  Mapped to W25Q Flash Chip Status Registers
 *        - Holds 1 8-bit register accessible as a bit-field for individual status bits
 *        - These are only for decoding a value that was JUST read from the chip.
 */
typedef union {
    struct {
        uint8_t SRP1 : 1;
        /* Quad Enable Bit: Enables Quad I/O - Writable
        When set to 0 - /WP pin and /HOLD are enabled
        When set to 1 - Quad IO2 and IO3 pins are enabled, and /WP and /HOLD functions are disabled
        SHOULD NEVER be set to 1 if the /WP or /HOLD pins are tied directly to the power supply or ground during standard SPI or Dual SPI operation
        */
        uint8_t QE : 1;
        /* Reserved */
        uint8_t RES0 : 1;
        /* Security Register Lock Bits: provide the write protect control and status to the Security Registers*/
        uint8_t LB : 3;
        /* Complement Protect Bit: Protects the array from program and erase operations */
        uint8_t CMP : 1;
        /* Erase/Program Suspend Status Bit: Indicates if an erase or program operation is suspended 
        set to 1 after executing a Erase/Program Suspend instruction (75h)
        cleared to 0 by Erase/Program Resume (7Ah) instruction as well as a power-down, power-up cycle
        */
        uint8_t SUS : 1;
    } bits;
    uint8_t value;
} w25q_sr2_t;
_Static_assert(sizeof(w25q_sr2_t) == 1, "SR2 must be one byte");

/* Datasheet maximums (W25Q128JV: page 3 ms, sector 400 ms, SR 15 ms, chip 200 s) with margin */
#define TIMEOUT_PAGE_PROGRAM_MS 5U
#define TIMEOUT_SECTOR_ERASE_MS 500U
#define TIMEOUT_WRITE_SR_MS     30U
#define TIMEOUT_CHIP_ERASE_MS   250000U

/** JEDEC ID that w25q_init() accepts: manufacturer, memory type, capacity. */
#define W25Q_MANUFACTURER_JEDEC_ID 0xEFU   /**< Winbond */
#define W25Q_MEMORY_TYPE_JEDEC_ID  0x40U   /**< W25Q32JV, W25Q64JV, W25Q128JV, W25Q256JV */
#define W25Q_SIZE_JEDEC_ID         0x18U   /**< 2^24 B = 16 MB (W25Q128JV). 0x16 for a 4 MB W25Q32JV */

/** Largest unit one program operation can write, in bytes. */
#define W25Q_PAGE_SIZE   256u

/** Smallest unit that can be erased, in bytes. Also the littlefs block size. */
#define W25Q_SECTOR_SIZE 4096u

/** Size of the simulated chip used by host-side tests (not used on target). */
#ifndef W25Q_FAKE_SIZE
#define W25Q_FAKE_SIZE (4u * 1024u * 1024u)
#endif

/** Result of every driver call. */
typedef enum {
    W25Q_OK = 0,           /**< Success. */
    W25Q_ERR_PARAM,        /**< NULL pointer, out of range, misaligned, or crosses a page. */
    W25Q_ERR_BUS,          /**< OCTOSPI transfer failed, or a status register write did not stick. */
    W25Q_ERR_ID,           /**< JEDEC ID is not a supported W25Q part. */
    W25Q_ERR_TIMEOUT,      /**< The chip stayed busy longer than the datasheet maximum. */
    W25Q_ERR_NOT_INIT,     /**< w25q_init() has not succeeded yet. */
    W25Q_ERR_BUSY,         /**< The bus is held for the USB drive (w25q_hold()), or, for a *_held function, it is not. */
    W25Q_ERR_CONTEXT,      /**< Called from an interrupt, before the scheduler started, or w25q_release() from the wrong task. */
} w25q_err_t;

/*****************************************************************************/
/* Setup                                                                     */
/*****************************************************************************/

/**
 * @brief  Reads the 3-byte JEDEC ID (manufacturer, memory type, capacity).
 * @param[out] id  Receives EF 40 18 for a W25Q128JV (EF 40 16 for a W25Q32JV).
 * @return W25Q_OK, W25Q_ERR_PARAM or W25Q_ERR_BUS.
 * @note   Does not check the ID and works before w25q_init(): useful to debug wiring.
 */
w25q_err_t w25q_read_jedec_id(uint8_t id[3]);

/**
 * @brief  Initializes the chip. Must succeed before any other read, program or erase.
 *
 * Steps: software reset (0x66 + 0x99), JEDEC ID check, clears the block
 * protection bits (BP, TB, SEC, CMP) and sets the QE bit so IO2/IO3 work as
 * data lines. Status register writes are non-volatile and only happen when a
 * bit actually has to change.
 *
 * @return W25Q_OK, W25Q_ERR_ID if the chip is not the expected W25Q (EF 40 18 for 16 MB),
 *         W25Q_ERR_BUS or W25Q_ERR_TIMEOUT.
 * @note   Calling it again is safe (it is how littlefs re-initializes the chip).
 */
w25q_err_t w25q_init(void);

/**
 * @brief  Size of the chip found by w25q_init().
 * @return Size in bytes (16777216 for a W25Q128JV), or 0 if not initialized.
 */
uint32_t w25q_size(void);

/*****************************************************************************/
/* Main API: what littlefs and the USB drive use                             */
/*****************************************************************************/

/**
 * @brief  Reads any number of bytes from any address.
 * @param  addr  Start address, 0 .. w25q_size() - 1.
 * @param[out] buf  Destination, len bytes.
 * @param  len   Number of bytes; [addr, addr + len) must be inside the chip.
 * @return W25Q_OK, W25Q_ERR_NOT_INIT, W25Q_ERR_PARAM or W25Q_ERR_BUS.
 * @note   Uses the read mode selected inside w25q.c (dual output, 0x3B). The
 *         program and erase functions wait for the chip, so it is never busy here.
 */
w25q_err_t w25q_read(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Programs up to one page with the quad page program (0x32).
 * @param  addr  Start address.
 * @param  buf   Data to write.
 * @param  len   1 .. 256 bytes; [addr, addr + len) must stay inside one 256 B page.
 * @return W25Q_OK, W25Q_ERR_NOT_INIT, W25Q_ERR_PARAM, W25Q_ERR_BUS or W25Q_ERR_TIMEOUT.
 * @note   Only clears bits (1 to 0): the area must be erased first, or the result
 *         is the AND of old and new data. Blocks until done (typ 0.4 ms, max 3 ms).
 */
w25q_err_t w25q_program_page(uint32_t addr, const uint8_t *buf, size_t len);

/**
 * @brief  Erases one 4 KB sector to 0xFF.
 * @param  addr  Start of the sector (multiple of 4096).
 * @return W25Q_OK, W25Q_ERR_NOT_INIT, W25Q_ERR_PARAM, W25Q_ERR_BUS or W25Q_ERR_TIMEOUT.
 * @note   Blocks until done: typ 45 ms, max 400 ms. Sleeps one tick between
 *         status polls, so other tasks run (the bus stays locked).
 */
w25q_err_t w25q_erase_sector(uint32_t addr);

/**
 * @brief  Erases the whole chip to 0xFF.
 * @return W25Q_OK, W25Q_ERR_NOT_INIT, W25Q_ERR_BUS or W25Q_ERR_TIMEOUT.
 * @note   Blocks until done: typ 40 s, max 200 s (W25Q128JV). Other flash
 *         users wait for the bus that whole time.
 */
w25q_err_t w25q_erase_chip(void);

/*****************************************************************************/
/* Holding the bus for an interrupt (the USB drive)                          */
/*****************************************************************************/

/**
 * @brief  Takes the OCTOSPI bus mutex for the calling task and keeps it until
 *         w25q_release(), so an interrupt can use the *_held functions.
 * @return W25Q_OK, W25Q_ERR_NOT_INIT, W25Q_ERR_BUSY (already held),
 *         W25Q_ERR_CONTEXT (not a task) or W25Q_ERR_BUS.
 * @note   Waits for a command another task is running. While held, every
 *         locking function returns W25Q_ERR_BUSY instead of waiting, so the
 *         holding task can't deadlock on itself. Used by "usbon".
 */
w25q_err_t w25q_hold(void);

/**
 * @brief  Gives the bus back after w25q_hold().
 * @return W25Q_OK, W25Q_ERR_PARAM (not held), W25Q_ERR_CONTEXT (not the task
 *         that called w25q_hold(): FreeRTOS mutexes belong to one task) or W25Q_ERR_BUS.
 * @note   Used by "usboff".
 */
w25q_err_t w25q_release(void);

/**
 * @brief  w25q_read() for the holder of w25q_hold(). No locking, so it works
 *         from an interrupt.
 * @return As w25q_read(), or W25Q_ERR_BUSY if the bus is not held.
 */
w25q_err_t w25q_read_held(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  w25q_program_page() for the holder of w25q_hold(). No locking.
 * @return As w25q_program_page(), or W25Q_ERR_BUSY if the bus is not held.
 */
w25q_err_t w25q_program_page_held(uint32_t addr, const uint8_t *buf, size_t len);

/**
 * @brief  w25q_erase_sector() for the holder of w25q_hold(). No locking, no sleeping.
 * @return As w25q_erase_sector(), or W25Q_ERR_BUSY if the bus is not held.
 * @note   Busy-waits up to 400 ms. From an interrupt above the HAL tick
 *         priority the timeout can't run out, since HAL_GetTick() stops.
 */
w25q_err_t w25q_erase_sector_held(uint32_t addr);

/*****************************************************************************/
/* Other read and program modes (diagnostics and fallback)                   */
/*****************************************************************************/

/**
 * @brief  Fast Read (0x0B, 1-1-1): everything on one data line.
 * @note   Same parameters and return values as w25q_read(). Half the speed of
 *         dual I/O, but the most tolerant of poor wiring.
 */
w25q_err_t w25q_read_single(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Fast Read Dual Output (0x3B, 1-1-2): address on one line, data on two.
 * @note   Same parameters and return values as w25q_read(). This is what
 *         w25q_read() currently uses.
 */
w25q_err_t w25q_read_dual_out(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Fast Read Dual I/O (0xBB, 1-2-2): address, mode byte and data on two lines.
 * @note   Same parameters and return values as w25q_read().
 */
w25q_err_t w25q_read_dual_io(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Fast Read Quad Output (0x6B, 1-1-4): address on one line, data on four.
 * @note   Same parameters and return values as w25q_read().
 */
w25q_err_t w25q_read_quad_out(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Fast Read Quad I/O (0xEB, 1-4-4): address, mode byte and data on four lines.
 * @note   Same parameters and return values as w25q_read(). The mode byte is
 *         0xFF, so the chip never enters continuous read mode.
 */
w25q_err_t w25q_read_quad_io(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief  Quad I/O read (0xEB) with a chosen number of dummy clocks (normally 4).
 * @note   Debug only: for finding the right dummy count on a new board.
 */
w25q_err_t w25q_read_quad_io_dummy(uint32_t addr, uint8_t *buf, size_t len, uint8_t dummy);

/**
 * @brief  Page program on one data line (0x02, 1-1-1).
 * @note   Same parameters, rules and return values as w25q_program_page(). Useful
 *         to tell a wiring fault on IO2/IO3 apart from a programming problem.
 */
w25q_err_t w25q_program_page_single(uint32_t addr, const uint8_t *buf, size_t len);

/**
 * @brief  Reads the manufacturer and device ID on 1, 2 or 4 lines (0x90 / 0x92 / 0x94).
 * @param  lines  1, 2 or 4.
 * @param[out] id  Receives EF 17 for a W25Q128JV (EF 15 for a W25Q32JV).
 * @return W25Q_OK, W25Q_ERR_PARAM or W25Q_ERR_BUS.
 * @note   Debug only: if 1 line works but 2 or 4 do not, check IO1, IO2 and IO3.
 */
w25q_err_t w25q_read_mfr_dev_id(uint8_t lines, uint8_t id[2]);

#endif /* W25Q_H */
