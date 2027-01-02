#pragma once
#include "port.h"

hal_status_t clearIrqRadio(void);
hal_status_t getAndClearIrqsRadio(uint32_t *irqs);
hal_status_t initRadio(void);

hal_status_t transmitDataRadio(uint8_t data[]);
hal_status_t setRxRadio(void);
hal_status_t readRxFifoRadio(uint8_t data[]);