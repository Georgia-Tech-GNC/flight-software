#include "adis16500.h"
#include "FreeRTOS.h"
#include "message_buffer.h"
#include "user_time.h"
#include "port.h"
#include "isr.h"
#include "string.h"
#include "stdatomic.h"
#include "task.h"

#define ADIS_SWAP_BYTES(a, b) ((int16_t)((((uint16_t)a) << 8) | (((uint16_t)b) & 0xFF)))

#define ADIS_PROD_ID_REG 0x72U
#define ADIS_DIAG_STAT_REG 0x02U
#define ADIS_MSC_CTRL_REG 0x60U

#define ADIS16500_PROD_ID 16500U
#define ADIS_DIAG_STAT_MASK 0x07FE
#define ADIS_MSC_CTRL_BURST32 0x0200U

#define ADIS_MSC_CTRL_WRITE_TIME_US 200U
#define ADIS_SPI_TIMEOUT_MS 2000U
#define ADIS_STALL_TIME_US 16U

#define ADIS_BURST32_SIZE 34U
#define ADIS_BURST32_CHECKSUM_START 2U
#define ADIS_BURST32_CHECKSUM_END 32U

#define ADIS_GLOB_CMD_REG         0x68U
#define ADIS_GLOB_CMD_SW_RESET    0x80U
#define ADIS_SW_RESET_TIME_MS     300U
#define ADIS_FLUSH_WORDS          16U

#define ADIS_GYRO32_SCALE_DPS (1.0f / 655360.0f)
#define ADIS_ACCEL32_SCALE_MPS2 (1.0f / 5351254.0f)

static struct { 
    SPI_HandleTypeDef* spi_handle;
    uint16_t cs_pin;
    GPIO_TypeDef *cs_pin_port;
} adis16500;

static __attribute__((section(".dma"), aligned(32))) uint8_t adis_tx_dma_buff[ADIS_BURST32_SIZE];
static __attribute__((section(".dma"), aligned(32))) uint8_t adis_rx_dma_buff[ADIS_BURST32_SIZE];

static atomic_bool do_reads = false;
static atomic_bool read_active = false;
static MessageBufferHandle_t adis_message_buffer;
static uint64_t transfer_start_ts;

void adis_start_transfer() {
    atomic_store(&do_reads, true);
}

void adis_stop_transfer() {
    atomic_store(&do_reads, false);
}

bool status_is_ok(uint16_t imu_status) {
    return (imu_status & ADIS_DIAG_STAT_MASK) == 0;
}

static uint16_t adis_read_be_u16(const uint8_t* data) {
    return (uint16_t)(((uint16_t)data[0] << 8) | (uint16_t)data[1]);
}

static int32_t adis_read_burst_i32(const uint8_t* low_word, const uint8_t* high_word) {
    uint32_t low = adis_read_be_u16(low_word);
    uint32_t high = adis_read_be_u16(high_word);
    return (int32_t)((high << 16) | low);
}

static bool adis_read_reg(uint8_t address, uint16_t* out) {
    uint8_t txbuf[2] = {address & 0x7FU, 0x00U};
    uint8_t rxbuf[2] = {0x00U, 0x00U};

    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
    delay_us(3);
    if (HAL_SPI_TransmitReceive(adis16500.spi_handle, txbuf, rxbuf, 2, ADIS_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        return false;
    }
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    delay_us(ADIS_STALL_TIME_US);

    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
    delay_us(3);
    if (HAL_SPI_TransmitReceive(adis16500.spi_handle, txbuf, rxbuf, 2, ADIS_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        return false;
    }
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    delay_us(ADIS_STALL_TIME_US);

    *out = (uint16_t)ADIS_SWAP_BYTES(rxbuf[0], rxbuf[1]);
    return true;
}

static bool adis_write_reg(uint8_t address, uint16_t value, uint64_t write_prop_time_us) {
    uint8_t txbuf[4] = {address | 0x80U, (uint8_t)(value & 0xFF), (uint8_t)((address + 1) | 0x80U), (uint8_t)(value >> 8)};

    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
    delay_us(3);
    if (HAL_SPI_Transmit(adis16500.spi_handle, txbuf, 2, ADIS_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        return false;
    }
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    delay_us(ADIS_STALL_TIME_US);

    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
    delay_us(3);
    if (HAL_SPI_Transmit(adis16500.spi_handle, txbuf + 2, 2, ADIS_SPI_TIMEOUT_MS) != HAL_OK) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        return false;
    }
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    delay_us(write_prop_time_us);
    return true;
}

static bool adis_write_verify_reg(uint8_t address, uint16_t value, uint64_t write_prop_time_us) {
    if (!adis_write_reg(address, value, write_prop_time_us)) { return false; }
    uint16_t out;
    if (!adis_read_reg(address, &out)) { return false; }
    return out == value;
}

void adis16500_spi_tx_rx_cplt_callback() {
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);

    uint16_t checksum = 0;
    BaseType_t pxHigherPriorityTaskWoken = pdFALSE; 

    for (uint32_t i = ADIS_BURST32_CHECKSUM_START; i < ADIS_BURST32_CHECKSUM_END; i++) {
        checksum += adis_rx_dma_buff[i];
    }
    if (checksum == adis_read_be_u16(&adis_rx_dma_buff[ADIS_BURST32_CHECKSUM_END])) {
        adis_burst_read_t reading;
        reading.imu_status = adis_read_be_u16(&adis_rx_dma_buff[2]);
        reading.gyro_x = (float)adis_read_burst_i32(&adis_rx_dma_buff[4], &adis_rx_dma_buff[6]) * ADIS_GYRO32_SCALE_DPS;
        reading.gyro_y = (float)adis_read_burst_i32(&adis_rx_dma_buff[8], &adis_rx_dma_buff[10]) * ADIS_GYRO32_SCALE_DPS;
        reading.gyro_z = (float)adis_read_burst_i32(&adis_rx_dma_buff[12], &adis_rx_dma_buff[14]) * ADIS_GYRO32_SCALE_DPS;
        reading.accel_x = (float)adis_read_burst_i32(&adis_rx_dma_buff[16], &adis_rx_dma_buff[18]) * ADIS_ACCEL32_SCALE_MPS2;
        reading.accel_y = (float)adis_read_burst_i32(&adis_rx_dma_buff[20], &adis_rx_dma_buff[22]) * ADIS_ACCEL32_SCALE_MPS2;
        reading.accel_z = (float)adis_read_burst_i32(&adis_rx_dma_buff[24], &adis_rx_dma_buff[26]) * ADIS_ACCEL32_SCALE_MPS2;
        reading.time = transfer_start_ts;
        
        xMessageBufferSendFromISR(adis_message_buffer, &reading, sizeof(adis_burst_read_t), &pxHigherPriorityTaskWoken); 
    }

    atomic_store(&read_active, false);
    portYIELD_FROM_ISR(pxHigherPriorityTaskWoken);
}

void adis16500_spi_error_callback() {
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    atomic_store(&read_active, false);
}

void adis16500_data_ready_callback() {
    if (!atomic_load(&do_reads)) { return; }
    bool expected_false = false;
    if (!atomic_compare_exchange_strong(&read_active, &expected_false, true)) { return; }

    transfer_start_ts = get_us_time();

    // Lower the CS pin to start the read and wait >200ns
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
    delay_us(1);

    // Send address 0x6800 to indicate start of burst read
    adis_tx_dma_buff[0] = 0x68U;
    adis_tx_dma_buff[1] = 0x00U;
    memset(adis_rx_dma_buff, 0, ADIS_BURST32_SIZE);

    if (
        HAL_SPI_TransmitReceive_DMA(adis16500.spi_handle, adis_tx_dma_buff, adis_rx_dma_buff, ADIS_BURST32_SIZE)
        != HAL_OK
    ) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        atomic_store(&read_active, false);
    }
}

/** Clocks out ADIS_FLUSH_WORDS words of 0x0000 */
static bool adis_flush_spi(void) {
    uint8_t zeros[2] = {0x00U, 0x00U};
    for (uint32_t i = 0; i < ADIS_FLUSH_WORDS; i++) {
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_RESET);
        delay_us(3);
        const HAL_StatusTypeDef status = HAL_SPI_Transmit(adis16500.spi_handle, zeros, 2, ADIS_SPI_TIMEOUT_MS);
        HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
        delay_us(ADIS_STALL_TIME_US);
        if (status != HAL_OK) { return false; }
    }   
    uint8_t more_zeros[36] = {0};
    HAL_SPI_Transmit(adis16500.spi_handle, more_zeros, 36, ADIS_SPI_TIMEOUT_MS);
    return true;
}

/** Perform software reset */
static bool adis_software_reset(void) {
    if (!adis_write_reg(ADIS_GLOB_CMD_REG, ADIS_GLOB_CMD_SW_RESET, 0)) {
        return false;
    }
    delay_ms(ADIS_SW_RESET_TIME_MS);
    return true;
}

uint32_t ADIS_ERROR_CODE = 0;

bool adis_init(SPI_HandleTypeDef *spi_handle, uint16_t cs_pin, GPIO_TypeDef *cs_pin_port, MessageBufferHandle_t msg_buffer) {
    adis16500.spi_handle = spi_handle;
    adis16500.cs_pin = cs_pin;
    adis16500.cs_pin_port = cs_pin_port;
    adis_message_buffer = msg_buffer;

    if (adis16500.spi_handle == NULL || adis16500.cs_pin_port == NULL || msg_buffer == NULL) {
        ADIS_ERROR_CODE = 0x10000; 
        return false; 
    }
    HAL_GPIO_WritePin(adis16500.cs_pin_port, adis16500.cs_pin, GPIO_PIN_SET);
    delay_ms(350);
    
    if (!adis_flush_spi()) {
        ADIS_ERROR_CODE = 0x20000;
        return false;
    }
    if (!adis_software_reset()) { 
        ADIS_ERROR_CODE = 0x30000;
        return false; 
    }

    uint16_t prod_id; 
    if (!adis_read_reg(ADIS_PROD_ID_REG, &prod_id) || prod_id != ADIS16500_PROD_ID) { 
        ADIS_ERROR_CODE = 0x40000 | (uint32_t)prod_id;
        return false; 
    }
    
    uint16_t status;
    if (!adis_read_reg(ADIS_DIAG_STAT_REG, &status) || !status_is_ok(status)) { 
        ADIS_ERROR_CODE = 0x50000 | (uint32_t)status;
        return false; 
    }

    if (!adis_write_verify_reg(ADIS_MSC_CTRL_REG, ADIS_MSC_CTRL_BURST32, ADIS_MSC_CTRL_WRITE_TIME_US)) { 
        ADIS_ERROR_CODE = 0x60000;
        return false; 
    }

    return true;
}
