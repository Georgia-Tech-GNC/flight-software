#ifndef ADIS16500_H
#define ADIS16500_H

#include "main.h"
#include "FreeRTOS.h"
#include "message_buffer.h"



typedef struct ADISBurstRead {
  uint16_t  imu_status;
  float accel_x;
  float accel_y;
  float accel_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;
  uint64_t time;
} adis_burst_read_t;

bool adis_init(SPI_HandleTypeDef *spi_handle, uint16_t cs_pin, GPIO_TypeDef *cs_pin_port, MessageBufferHandle_t adis_message_buffer);

void adis_start_transfer();
void adis_stop_transfer();

bool status_is_ok(uint16_t imu_status);

extern uint32_t ADIS_ERROR_CODE;

#endif