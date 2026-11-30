#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <nanoprintf.h>

#include "globals.h"
#include "cpt9091a.h"

const TickType_t MASTER_FREQUENCY = pdMS_TO_TICKS(3);


void master_task(void *_params) {
    UNUSED(_params);
    rgb_led_set(&rgb_led, 0, 255, 0);

    TickType_t next_loop_time = xTaskGetTickCount();

    while (true) {
        double altitude = lps25hbtr_get_altitude(&lps25hbtr_data);
        lsm6dsv_raw_samples_t samples;
        lsm6dsv_read_fifo(&lsm6dsv, &samples);
        
        char buf[256];
        uint16_t sz = (uint16_t)npf_snprintf(buf, 256, "Altitude: %.4f\r\n", altitude);
        WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) buf, sz, HAL_MAX_DELAY););

        vTaskDelayUntil(&next_loop_time, MASTER_FREQUENCY);
    }
}