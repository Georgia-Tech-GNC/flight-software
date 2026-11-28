#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <string.h>

#include "globals.h"
#include "cpt9091a.h"

static void init_failed(char* reason) {
    uint16_t reason_len = (uint16_t)strlen(reason);
    while (true) {
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (uint8_t*)"INITIALIZATION FAILED: ", 23, HAL_MAX_DELAY);
            HAL_UART_Transmit(uart, (uint8_t*)reason, reason_len, HAL_MAX_DELAY);
        );
        HAL_Delay(250);
    }
}

static void init(void) {
    if (!servo_init(&servo_pitch,
        &servo_tim,
        servo_pitch_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    )) { init_failed("Pitch servo initialization failed.\r\n"); }

    if (!servo_init(&servo_yaw,
        &servo_tim,
        servo_yaw_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    )) { init_failed("Yaw servo initialization failed.\r\n"); }

    
    if (!cpt9091a_init(&buzzer_dac, &buzzer_tim)) { init_failed("Buzzer initialization failed.\r\n"); }

    if (!lps25hbtr_initialize(&lps25hbtr_data)) { init_failed("Barometer initialization failed.\r\n"); }
}

void init_task(void *_params) {
    UNUSED(_params);

    WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "Initializing...\r\n", 17, HAL_MAX_DELAY););

    init();

    WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "Done initializing.\r\n", 20, HAL_MAX_DELAY););

    vTaskDelete(NULL);
}