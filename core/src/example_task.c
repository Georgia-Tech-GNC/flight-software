#include "port.h"
#include "FreeRTOS.h"
#include "task.h"
#include "example_task.h"
#include <string.h>
#include <stdio.h>
#include "isr.h"

void example_task(void *_params) {
    UNUSED(_params);

    while (true) {
        vTaskDelay(400);
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (uint8_t *) "Hello, world!\r\n", (uint16_t) 15, HAL_MAX_DELAY);
        );
        
        GPIO_PinState gpio = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);

        if (gpio == GPIO_PIN_SET) {
            WITH_UART(debug,
                HAL_UART_Transmit(uart, (uint8_t *) "Sam is gay\r\n", (uint16_t) 12, HAL_MAX_DELAY);
            );
        } else {
            WITH_UART(debug,
                HAL_UART_Transmit(uart, (uint8_t *) "NOT CONNECTED\r\n", (uint16_t) 15, HAL_MAX_DELAY);
            );
        }
    }
        
}


