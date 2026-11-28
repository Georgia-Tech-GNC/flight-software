#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <nanoprintf.h>

#include "globals.h"
#include "cpt9091a.h"

void master_task(void *_params) {
    UNUSED(_params);
    rgb_led_set(&rgb_led, 0, 255, 0);

    while (true) {
        double altitude = lps25hbtr_get_altitude(&lps25hbtr_data);
        
        char buf[256];
        uint16_t sz = (uint16_t)npf_snprintf(buf, 256, "Altitude: %.4f\r\n", altitude);
        WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) buf, sz, HAL_MAX_DELAY););
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}