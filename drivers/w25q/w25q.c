/**
 * @file    w25q.c
 * @brief   W25Q driver on the STM32 OCTOSPI peripheral. See w25q.h for the API.
 *
 * Every command goes through xfer(), which fills one OSPI_RegularCmdTypeDef from
 * a small w25q_cmd_t description (instruction, address lines, mode byte, dummy
 * clocks, data lines) and runs it in blocking (polling) mode. Programs and
 * erases end with wait_ready(), which polls the BUSY bit of status register 1.
 *
 * Read mode: w25q_read() uses dual output (0x3B). Dual I/O (0xBB) and the quad
 * reads are implemented but were unreliable on the breadboard prototype; switch
 * the one line in w25q_read() (and in w25q_read_held() for USB) to change it.
 *
 * Locking: every public function takes the OCTOSPI mutex (WITH_OSPI from
 * port.h) around a whole operation, e.g. write enable + program + wait. The
 * static helpers below take the locked handle as a parameter and never lock,
 * so nothing locks twice. The *_held functions use the handle taken by
 * w25q_hold() instead (USB drive, see w25q.h).
 *
 * Compiled only on targets whose platform.yaml lists a w25q device on an
 * "ospi:" bus and whose CubeMX config enables OCTOSPI (W25Q_AVAILABLE, see w25q.h).
 */

#include "w25q.h"

#if W25Q_AVAILABLE

#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

/*********************************/
/***** Chip select *****/
/*********************************/

/* The W25Q chip select is either a GPIO output or the OCTOSPIM_P1_NCS alternate function.
 * If it is a GPIO, it must be configured as an output, and set High at startup.
 * If it is the alternate function, the peripheral drives it automatically.
 */
#if defined(FLASH_CS_GPIO_PORT) && defined(FLASH_CS_PIN)
#define cs_low()  HAL_GPIO_WritePin(FLASH_CS_GPIO_PORT, FLASH_CS_PIN, GPIO_PIN_RESET)
#define cs_high() HAL_GPIO_WritePin(FLASH_CS_GPIO_PORT, FLASH_CS_PIN, GPIO_PIN_SET)
#else
/* Default: nCS is the OCTOSPIM_P1_NCS alternate function, driven by the peripheral */
#define cs_low()  ((void)0)
#define cs_high() ((void)0)
#endif

/****************************************/
/***** W25Q commands *****/
/****************************************/

#define W25Q_CMD_WRITE_ENABLE      0x06U
#define W25Q_CMD_ENABLE_RESET      0x66U
#define W25Q_CMD_RESET             0x99U
#define W25Q_CMD_READ_JEDEC_ID     0x9FU

#define W25Q_CMD_READ_SR1          0x05U
#define W25Q_CMD_READ_SR2          0x35U
#define W25Q_CMD_WRITE_SR1         0x01U
#define W25Q_CMD_WRITE_SR2         0x31U

#define W25Q_CMD_FAST_READ         0x0BU
#define W25Q_CMD_PAGE_PROGRAM      0x02U

#define W25Q_CMD_FAST_READ_DUAL_OUT 0x3BU
#define W25Q_CMD_FAST_READ_DUAL_IO  0xBBU
#define W25Q_CMD_FAST_READ_QUAD_OUT 0x6BU

#define W25Q_CMD_FAST_READ_QUAD_IO 0xEBU
#define W25Q_CMD_PAGE_PROGRAM_QUAD 0x32U

#define W25Q_CMD_SECTOR_ERASE      0x20U
#define W25Q_CMD_CHIP_ERASE        0xC7U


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
 * @brief Flash Chip Status Register 1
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

/*******************************/
/***** Device state *****/
/*******************************/

typedef struct {
    uint32_t size;                        // size in bytes, from JEDEC ID. 0 until initialization.
    OSPI_HandleTypeDef *volatile held;    // bus handle while w25q_hold() is active, else NULL
    TaskHandle_t holder;                  // task that called w25q_hold()
} w25q_dev_t;

static w25q_dev_t s_dev = {
    .size   = 0,
    .held   = NULL,
    .holder = NULL,
};

/** @return true once w25q_init() has succeeded */
static bool is_ready(void) {
    return s_dev.size != 0;
}

/**
 * Checks that the caller may take the OCTOSPI mutex: a task, with the
 * scheduler running, while the bus is not held for the USB drive.
 * An interrupt can't block on a mutex, so it gets W25Q_ERR_CONTEXT instead.
 */
static w25q_err_t lock_check(void) {
    if (xPortIsInsideInterrupt() || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return W25Q_ERR_CONTEXT;
    }
    if (s_dev.held != NULL) {
        return W25Q_ERR_BUSY;   // w25q_hold() gave the chip to USB: don't wait for usboff
    }
    return W25Q_OK;
}

/*******************************************/
/***** Generic OCTOSPI command helper *****/
/*******************************************/

/** Flash command. Fields left at 0 mean they are not used. */
typedef struct {
    uint8_t  instr;
    uint8_t  addr_lines;   // 0 = no address, 1, 2 or 4 lines (24-bit address)
    uint32_t addr;
    uint8_t  mode_lines;   // 0 = no mode byte, 2 or 4 = send one mode byte on that many lines
    uint8_t  dummy;        // dummy clocks
    uint8_t  data_lines;   // 0 = no data, 1, 2 or 4 lines
} w25q_cmd_t;

static uint32_t addr_mode(uint8_t num_lines) {
    return num_lines == 4u ? HAL_OSPI_ADDRESS_4_LINES
         : num_lines == 2u ? HAL_OSPI_ADDRESS_2_LINES
         : num_lines == 1u ? HAL_OSPI_ADDRESS_1_LINE
                           : HAL_OSPI_ADDRESS_NONE;
}

static uint32_t data_mode(uint8_t num_lines) {
    return num_lines == 4u ? HAL_OSPI_DATA_4_LINES
         : num_lines == 2u ? HAL_OSPI_DATA_2_LINES
         : num_lines == 1u ? HAL_OSPI_DATA_1_LINE
                           : HAL_OSPI_DATA_NONE;
}

/** Runs one command, receiving into rx or transmitting tx for len bytes.
 *  The caller holds the bus: ospi comes from WITH_OSPI or w25q_hold(). */
static w25q_err_t xfer(OSPI_HandleTypeDef *ospi, const w25q_cmd_t *c,
                       uint8_t *rx, const uint8_t *tx, size_t len) {
    OSPI_RegularCmdTypeDef cmd = {0};

    cmd.OperationType      = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId            = HAL_OSPI_FLASH_ID_1;

    cmd.Instruction        = c->instr;
    cmd.InstructionMode    = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;

    cmd.Address            = c->addr;
    cmd.AddressMode        = addr_mode(c->addr_lines);
    cmd.AddressSize        = HAL_OSPI_ADDRESS_24_BITS;
    cmd.AddressDtrMode     = HAL_OSPI_ADDRESS_DTR_DISABLE;

    if (c->mode_lines) {
        // M5-M4 != 10b keeps the chip out of continuous read mode
        cmd.AlternateBytes        = 0xFFU;
        cmd.AlternateBytesMode    = c->mode_lines == 4u ? HAL_OSPI_ALTERNATE_BYTES_4_LINES
                                                        : HAL_OSPI_ALTERNATE_BYTES_2_LINES;
        cmd.AlternateBytesSize    = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
        cmd.AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;
    } else {
        cmd.AlternateBytesMode    = HAL_OSPI_ALTERNATE_BYTES_NONE;
    }

    cmd.DataMode    = data_mode(c->data_lines);
    cmd.DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE;
    cmd.NbData      = (uint32_t)len;

    cmd.DummyCycles = c->dummy;
    cmd.DQSMode     = HAL_OSPI_DQS_DISABLE;
    cmd.SIOOMode    = HAL_OSPI_SIOO_INST_EVERY_CMD;

    w25q_err_t err = W25Q_OK;

    cs_low();
    if (HAL_OSPI_Command(ospi, &cmd, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) {
        err = W25Q_ERR_BUS;
    } else if (rx &&
               HAL_OSPI_Receive(ospi, rx, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) {
        err = W25Q_ERR_BUS;
    } else if (tx &&
               // HAL takes a non-const pointer but only reads from it
               HAL_OSPI_Transmit(ospi, (uint8_t *)(uintptr_t)tx,
                                 HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) {
        err = W25Q_ERR_BUS;
    }
    cs_high();

    return err;
}

/****************************************************************/
/***** Internal functions: the caller already holds the bus *****/
/****************************************************************/

static w25q_err_t simple_cmd(OSPI_HandleTypeDef *ospi, uint8_t instr) {
    const w25q_cmd_t c = { .instr = instr };
    return xfer(ospi, &c, NULL, NULL, 0);
}

static w25q_err_t read_status_reg(OSPI_HandleTypeDef *ospi, uint8_t instr, uint8_t *value) {
    const w25q_cmd_t c = { .instr = instr, .data_lines = 1 };
    return xfer(ospi, &c, value, NULL, 1);
}

/**
 * Polls BUSY until the current program/erase finishes.
 * yield = true sleeps one tick between polls (erases: 45 ms to 200 s), so
 * lower priority tasks run while the chip works. The bus stays locked, so no
 * other task can start a flash command in the middle. Never true from an interrupt.
 */
static w25q_err_t wait_ready(OSPI_HandleTypeDef *ospi, uint32_t timeout_ms, bool yield) {
    const uint32_t start = HAL_GetTick();

    while (true) {
        w25q_sr1_t sr1 = { .value = 0 };
        const w25q_err_t err = read_status_reg(ospi, W25Q_CMD_READ_SR1, &sr1.value);
        if (err != W25Q_OK) {
            return err;
        }
        if (!sr1.bits.BUSY) {
            return W25Q_OK;
        }
        if ((HAL_GetTick() - start) > timeout_ms) {
            return W25Q_ERR_TIMEOUT;
        }
        if (yield) {
            vTaskDelay(1);
        }
    }
}

/** The chip clears the write enable latch after every program, erase or status
 * write, so it has to be set again before new operations. */
static w25q_err_t write_enable(OSPI_HandleTypeDef *ospi) {
    return simple_cmd(ospi, W25Q_CMD_WRITE_ENABLE);
}

/** Writes one status register (non-volatile) and waits for it to finish. */
static w25q_err_t write_status_reg(OSPI_HandleTypeDef *ospi, uint8_t instr, uint8_t value) {
    w25q_err_t err = write_enable(ospi);
    if (err != W25Q_OK) {
        return err;
    }

    const w25q_cmd_t c = { .instr = instr, .data_lines = 1 };
    err = xfer(ospi, &c, NULL, &value, 1);
    if (err != W25Q_OK) {
        return err;
    }

    return wait_ready(ospi, TIMEOUT_WRITE_SR_MS, false);
}

static w25q_err_t read_jedec_id(OSPI_HandleTypeDef *ospi, uint8_t id[3]) {
    const w25q_cmd_t c = { .instr = W25Q_CMD_READ_JEDEC_ID, .data_lines = 1 };
    return xfer(ospi, &c, id, NULL, 3);
}

/** Reset, ID check, protection off, QE on. The whole sequence runs under one lock. */
static w25q_err_t init_locked(OSPI_HandleTypeDef *ospi) {
    w25q_err_t err;

    // Software reset: 0x66 and 0x99 must be two separate commands
    if ((err = simple_cmd(ospi, W25Q_CMD_ENABLE_RESET)) != W25Q_OK) return err;
    if ((err = simple_cmd(ospi, W25Q_CMD_RESET)) != W25Q_OK) return err;
    HAL_Delay(1);   /* tRST = 30 us */

    // JEDEC ID: manufacturer, memory type, capacity (size = 2^capacity bytes).
    uint8_t id[3] = {0};
    if ((err = read_jedec_id(ospi, id)) != W25Q_OK) return err;
    if (id[0] != W25Q_MANUFACTURER_JEDEC_ID || id[1] != W25Q_MEMORY_TYPE_JEDEC_ID || id[2] != W25Q_SIZE_JEDEC_ID) {
        return W25Q_ERR_ID;
    }
    const uint32_t size = 1UL << id[2];

    w25q_sr1_t sr1 = { .value = 0 };
    w25q_sr2_t sr2 = { .value = 0 };
    if ((err = read_status_reg(ospi, W25Q_CMD_READ_SR1, &sr1.value)) != W25Q_OK) return err;

    // Clear block protection, otherwise programs/erases are ignored
    if (sr1.bits.BP != 0u || sr1.bits.TB || sr1.bits.SEC) {
        sr1.bits.BP  = 0;
        sr1.bits.TB  = 0;
        sr1.bits.SEC = 0;
        if ((err = write_status_reg(ospi, W25Q_CMD_WRITE_SR1, sr1.value)) != W25Q_OK) return err;
    }
    if ((err = read_status_reg(ospi, W25Q_CMD_READ_SR2, &sr2.value)) != W25Q_OK) return err;

    // QE turns /WP and /HOLD into IO2/IO3. Otherwise the chip ignores quad commands.
    // CMP = 0 to lock "no protection". Every other bit is written back as it was.
    const uint8_t old_sr2 = sr2.value;
    sr2.bits.QE  = 1;
    sr2.bits.CMP = 0;
    if (sr2.value != old_sr2) {
        if ((err = write_status_reg(ospi, W25Q_CMD_WRITE_SR2, sr2.value)) != W25Q_OK) return err;
        if ((err = read_status_reg(ospi, W25Q_CMD_READ_SR2, &sr2.value)) != W25Q_OK) return err;
        if (!sr2.bits.QE) {
            return W25Q_ERR_BUS;
        }
    }

    s_dev.size = size;
    return W25Q_OK;
}

/** [addr, addr + len) is a valid read range */
static w25q_err_t check_read(uint32_t addr, const uint8_t *buf, size_t len) {
    if (!is_ready()) {
        return W25Q_ERR_NOT_INIT;
    }
    if (buf == NULL || len == 0u || addr >= s_dev.size || len > s_dev.size - addr) {
        return W25Q_ERR_PARAM;
    }
    return W25Q_OK;
}

/** [addr, addr + len) is a valid page program range */
static w25q_err_t check_program(uint32_t addr, const uint8_t *buf, size_t len) {
    if (!is_ready()) {
        return W25Q_ERR_NOT_INIT;
    }
    if (buf == NULL || len == 0u || len > W25Q_PAGE_SIZE ||
        addr >= s_dev.size || len > s_dev.size - addr) {
        return W25Q_ERR_PARAM;
    }
    // The chip wraps around inside the page instead of moving to the next one
    if ((addr % W25Q_PAGE_SIZE) + len > W25Q_PAGE_SIZE) {
        return W25Q_ERR_PARAM;
    }
    return W25Q_OK;
}

static w25q_err_t check_erase_sector(uint32_t addr) {
    if (!is_ready()) {
        return W25Q_ERR_NOT_INIT;
    }
    if (addr >= s_dev.size || (addr % W25Q_SECTOR_SIZE) != 0u) {
        return W25Q_ERR_PARAM;
    }
    return W25Q_OK;
}

/** WEL, program (instr on data_lines), wait: all three under the caller's lock */
static w25q_err_t program_locked(OSPI_HandleTypeDef *ospi, uint8_t instr, uint8_t data_lines,
                                 uint32_t addr, const uint8_t *buf, size_t len) {
    w25q_err_t err = write_enable(ospi);
    if (err != W25Q_OK) {
        return err;
    }

    const w25q_cmd_t c = {
        .instr      = instr,
        .addr_lines = 1,
        .addr       = addr,
        .data_lines = data_lines,
    };
    err = xfer(ospi, &c, NULL, buf, len);
    if (err != W25Q_OK) {
        return err;
    }

    return wait_ready(ospi, TIMEOUT_PAGE_PROGRAM_MS, false);   // typ 0.4 ms: just poll
}

/** WEL, erase command, wait: all three under the caller's lock */
static w25q_err_t erase_locked(OSPI_HandleTypeDef *ospi, const w25q_cmd_t *c,
                               uint32_t timeout_ms, bool yield) {
    w25q_err_t err = write_enable(ospi);
    if (err != W25Q_OK) {
        return err;
    }

    err = xfer(ospi, c, NULL, NULL, 0);
    if (err != W25Q_OK) {
        return err;
    }

    return wait_ready(ospi, timeout_ms, yield);
}

/** Locks the bus for one read command (checks first) */
static w25q_err_t read_cmd(const w25q_cmd_t *c, uint8_t *buf, size_t len) {
    w25q_err_t err = check_read(c->addr, buf, len);
    if (err == W25Q_OK) {
        err = lock_check();
    }
    if (err == W25Q_OK) {
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? xfer(ospi, c, buf, NULL, len) : W25Q_ERR_BUS;
        );
    }
    return err;
}

/** Locks the bus for one page program (checks first) */
static w25q_err_t program_cmd(uint8_t instr, uint8_t data_lines,
                              uint32_t addr, const uint8_t *buf, size_t len) {
    w25q_err_t err = check_program(addr, buf, len);
    if (err == W25Q_OK) {
        err = lock_check();
    }
    if (err == W25Q_OK) {
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? program_locked(ospi, instr, data_lines, addr, buf, len)
                                 : W25Q_ERR_BUS;
        );
    }
    return err;
}

/********************************/
/***** Public API *****/
/********************************/

w25q_err_t w25q_read_jedec_id(uint8_t id[3]) {
    if (id == NULL) {
        return W25Q_ERR_PARAM;
    }
    w25q_err_t err = lock_check();
    if (err == W25Q_OK) {
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? read_jedec_id(ospi, id) : W25Q_ERR_BUS;
        );
    }
    return err;
}

w25q_err_t w25q_init(void) {
    w25q_err_t err = lock_check();
    if (err == W25Q_OK) {
        WITH_OSPI(w25q,
            s_dev.size = 0;
            err = (ospi != NULL) ? init_locked(ospi) : W25Q_ERR_BUS;
        );
    }
    return err;
}

uint32_t w25q_size(void) {
    return s_dev.size;
}

/***** Main read: the mode littlefs uses *****/
w25q_err_t w25q_read(uint32_t addr, uint8_t *buf, size_t len) {
    // Dual output (0x3B): 8 dummy clocks give the data lines time to turn around.
    // Dual I/O (0xBB) has none and misread the first bits on the breadboard.
    return w25q_read_dual_out(addr, buf, len);
    //return w25q_read_dual_io(addr, buf, len);
    //return w25q_read_single(addr, buf, len);
}

w25q_err_t w25q_program_page(uint32_t addr, const uint8_t *buf, size_t len) {
    return program_cmd(W25Q_CMD_PAGE_PROGRAM_QUAD, 4, addr, buf, len);
}

w25q_err_t w25q_erase_sector(uint32_t addr) {
    w25q_err_t err = check_erase_sector(addr);
    if (err == W25Q_OK) {
        err = lock_check();
    }
    if (err == W25Q_OK) {
        const w25q_cmd_t c = { .instr = W25Q_CMD_SECTOR_ERASE, .addr_lines = 1, .addr = addr };
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? erase_locked(ospi, &c, TIMEOUT_SECTOR_ERASE_MS, true)
                                 : W25Q_ERR_BUS;
        );
    }
    return err;
}

w25q_err_t w25q_erase_chip(void) {
    w25q_err_t err = is_ready() ? lock_check() : W25Q_ERR_NOT_INIT;
    if (err == W25Q_OK) {
        const w25q_cmd_t c = { .instr = W25Q_CMD_CHIP_ERASE };
        // Holds the bus for the whole erase (up to 200 s): other flash users wait
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? erase_locked(ospi, &c, TIMEOUT_CHIP_ERASE_MS, true)
                                 : W25Q_ERR_BUS;
        );
    }
    return err;
}

/***** Holding the bus for the USB drive *****/

w25q_err_t w25q_hold(void) {
    w25q_err_t err = lock_check();
    if (err != W25Q_OK) {
        return err;
    }
    OSPI_HandleTypeDef *ospi = bus_ospi_lock(BUS_OSPI_DEVICE_w25q);   // waits for any command in progress
    if (ospi == NULL) {
        return W25Q_ERR_BUS;
    }
    if (!is_ready()) {
        (void)bus_ospi_unlock(BUS_OSPI_DEVICE_w25q);
        return W25Q_ERR_NOT_INIT;
    }
    s_dev.holder = xTaskGetCurrentTaskHandle();
    s_dev.held   = ospi;   // set last: from here on the *_held functions work
    return W25Q_OK;
}

w25q_err_t w25q_release(void) {
    if (xPortIsInsideInterrupt()) {
        return W25Q_ERR_CONTEXT;
    }
    if (s_dev.held == NULL) {
        return W25Q_ERR_PARAM;
    }
    if (s_dev.holder != xTaskGetCurrentTaskHandle()) {
        return W25Q_ERR_CONTEXT;   // only the task that called w25q_hold() can give the mutex back
    }
    s_dev.held   = NULL;   // cleared first: the *_held functions stop before the mutex is given back
    s_dev.holder = NULL;
    return bus_ospi_unlock(BUS_OSPI_DEVICE_w25q) ? W25Q_OK : W25Q_ERR_BUS;
}

w25q_err_t w25q_read_held(uint32_t addr, uint8_t *buf, size_t len) {
    OSPI_HandleTypeDef *ospi = s_dev.held;
    if (ospi == NULL) {
        return W25Q_ERR_BUSY;   // not in usb mode
    }
    const w25q_err_t err = check_read(addr, buf, len);
    if (err != W25Q_OK) {
        return err;
    }
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ_DUAL_OUT,   // same mode as w25q_read()
        .addr_lines = 1,
        .addr       = addr,
        .dummy      = 8,
        .data_lines = 2,
    };
    return xfer(ospi, &c, buf, NULL, len);
}

w25q_err_t w25q_program_page_held(uint32_t addr, const uint8_t *buf, size_t len) {
    OSPI_HandleTypeDef *ospi = s_dev.held;
    if (ospi == NULL) {
        return W25Q_ERR_BUSY;
    }
    const w25q_err_t err = check_program(addr, buf, len);
    if (err != W25Q_OK) {
        return err;
    }
    return program_locked(ospi, W25Q_CMD_PAGE_PROGRAM_QUAD, 4, addr, buf, len);
}

w25q_err_t w25q_erase_sector_held(uint32_t addr) {
    OSPI_HandleTypeDef *ospi = s_dev.held;
    if (ospi == NULL) {
        return W25Q_ERR_BUSY;
    }
    const w25q_err_t err = check_erase_sector(addr);
    if (err != W25Q_OK) {
        return err;
    }
    const w25q_cmd_t c = { .instr = W25Q_CMD_SECTOR_ERASE, .addr_lines = 1, .addr = addr };
    return erase_locked(ospi, &c, TIMEOUT_SECTOR_ERASE_MS, false);   // may run in the USB interrupt: no sleeping
}

/***** Other read and program modes *****/
// Debug: 0xEB with a chosen dummy count. Mode byte stays 0xFF so the chip never enters continuous read mode.
w25q_err_t w25q_read_quad_io_dummy(uint32_t addr, uint8_t *buf, size_t len, uint8_t dummy) {
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ_QUAD_IO,
        .addr_lines = 4,
        .addr       = addr,
        .mode_lines = 4,
        .dummy      = dummy,
        .data_lines = 4,
    };
    return read_cmd(&c, buf, len);
}

w25q_err_t w25q_read_quad_io(uint32_t addr, uint8_t *buf, size_t len) {
    return w25q_read_quad_io_dummy(addr, buf, len, 4);
}

// Quad output read (0x6B, 1-1-4): address on IO0, 8 dummy clocks, data on IO0-IO3
w25q_err_t w25q_read_quad_out(uint32_t addr, uint8_t *buf, size_t len) {
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ_QUAD_OUT,
        .addr_lines = 1,
        .addr       = addr,
        .dummy      = 8,
        .data_lines = 4,
    };
    return read_cmd(&c, buf, len);
}

w25q_err_t w25q_read_single(uint32_t addr, uint8_t *buf, size_t len) {
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ,
        .addr_lines = 1,
        .addr       = addr,
        .dummy      = 8,
        .data_lines = 1,
    };
    return read_cmd(&c, buf, len);
}

// Single line page program (0x02, 1-1-1), for checking the quad lines
w25q_err_t w25q_program_page_single(uint32_t addr, const uint8_t *buf, size_t len) {
    return program_cmd(W25Q_CMD_PAGE_PROGRAM, 1, addr, buf, len);
}

// Dual output read (0x3B, 1-1-2): address on 1 line, 8 dummy clocks, data on IO0/IO1
w25q_err_t w25q_read_dual_out(uint32_t addr, uint8_t *buf, size_t len) {
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ_DUAL_OUT,
        .addr_lines = 1,
        .addr       = addr,
        .dummy      = 8,
        .data_lines = 2,
    };
    return read_cmd(&c, buf, len);
}

// Dual I/O read (0xBB, 1-2-2): address and mode byte on IO0/IO1, no dummy, data on IO0/IO1
w25q_err_t w25q_read_dual_io(uint32_t addr, uint8_t *buf, size_t len) {
    const w25q_cmd_t c = {
        .instr      = W25Q_CMD_FAST_READ_DUAL_IO,
        .addr_lines = 2,
        .addr       = addr,
        .mode_lines = 2,
        .dummy      = 0,
        .data_lines = 2,
    };
    return read_cmd(&c, buf, len);
}

// Debug: Manufacturer/Device ID on 1, 2 or 4 lines (0x90 / 0x92 / 0x94). Expect EF 17.
w25q_err_t w25q_read_mfr_dev_id(uint8_t lines, uint8_t id[2]) {
    if (id == NULL) return W25Q_ERR_PARAM;
    w25q_cmd_t c = { .addr = 0, .addr_lines = lines, .data_lines = lines };
    if (lines == 4u)      { c.instr = 0x94U; c.dummy = 4; c.mode_lines = 4; }
    else if (lines == 2u) { c.instr = 0x92U; c.mode_lines = 2; }
    else if (lines == 1u) { c.instr = 0x90U; }
    else return W25Q_ERR_PARAM;

    w25q_err_t err = lock_check();
    if (err == W25Q_OK) {
        WITH_OSPI(w25q,
            err = (ospi != NULL) ? xfer(ospi, &c, id, NULL, 2) : W25Q_ERR_BUS;
        );
    }
    return err;
}

#endif /* W25Q_AVAILABLE */
