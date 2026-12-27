#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <string.h>

#include "globals.h"
#include "telemetry_task.h"
#include "cpt9091a.h"
#include "mfc.h"
#include "user_time.h"

#include "lfs_app.h"
#include "nanoprintf.h"

volatile bool rgb_led_enabled = false;

lsm6dsv_config_t lsm6dsv_config = LSM6DSV_DEFAULT_CONFIG;

static void init_failed(const char *reason) {
    uint16_t reason_len = (uint16_t)strlen(reason);
    if (rgb_led_enabled) { rgb_led_set(&rgb_led, 255, 0, 0); }
    while (true) {
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (uint8_t*)"INITIALIZATION FAILED: ", 23, HAL_MAX_DELAY);
            HAL_UART_Transmit(uart, (const uint8_t *)reason, reason_len, HAL_MAX_DELAY);
        );
        delay_ms(250);
    }
}

static void init(void) {
    vTaskDelay(pdMS_TO_TICKS(100));
    
    rgb_led.htim = &rgb_led_tim;
    rgb_led.ch_r = rgb_led_red_tim_channel;
    rgb_led.ch_g = rgb_led_green_tim_channel;
    rgb_led.ch_b = rgb_led_blue_tim_channel;
    rgb_led.inverted = true;
    if (!rgb_led_init(&rgb_led)) { init_failed("RGB LED intialization failed"); }
    else { rgb_led_enabled = true; }    

    if (!servo_init(&servo_pitch,
        &servo_tim,
        servo_pitch_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    ) || !servo_enable(&servo_pitch)) { init_failed("Pitch servo initialization failed.\r\n"); } 
    servo_set_zero(&servo_pitch, 1600);

    if (!servo_init(&servo_yaw,
        &servo_tim,
        servo_yaw_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    ) || !servo_enable(&servo_yaw)) { init_failed("Yaw servo initialization failed.\r\n"); }
    servo_set_zero(&servo_yaw, 1450);
    
    if (!cpt9091a_init(&buzzer_dac, &buzzer_tim)) {
         init_failed("Buzzer initialization failed.\r\n"); }
 
    if (!lps25hbtr_initialize(&lps25hbtr_data, lps25hbtr_i2c_addr)) {
        WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "Barometer init failed with primary i2c addr... trying secondary.\r\n", 66, HAL_MAX_DELAY););
        if (!lps25hbtr_initialize(&lps25hbtr_data, lps25hbtr_i2c_addr + 1)) {
            init_failed("Barometer initialization failed.\r\n");
        }
    }

    if (!lsm6dsv_init(&lsm6dsv, &lsm6dsv_config, lsm6dsv_i2c_addr)) {
        WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "IMU init failed with primary i2c addr... trying secondary.\r\n", 60, HAL_MAX_DELAY););
        if (!lsm6dsv_init(&lsm6dsv, &lsm6dsv_config, lsm6dsv_i2c_addr + 1)) {
            init_failed("LSM6 initialization failed.\r\n");
        }
    }
    /*
    if (!adis_init(&hspi1,adis16500_spi_cs_pin, adis16500_spi_cs_port, adis_rcv_buffer_handle)) {
        char error_msg[256];
        npf_snprintf(error_msg, 256, "ADIS initialization failed with error code: %x\r\n", ADIS_ERROR_CODE); 
        init_failed(error_msg); 
    }
    */

    const char *can_err = telemetry_can_init();
    if (can_err != NULL) { init_failed(can_err); }

    lfs_start();

#ifdef SERVO_ZEROING_MODE
    vTaskResume(servo_zero_task_handle);
#else
    vTaskResume(master_task_handle);
    vTaskResume(logger_task_handle);
    vTaskResume(console_task_handle);
    vTaskResume(telemetry_task_handle);
#endif
}

void init_task(void *_params) {
    UNUSED(_params);

    WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "Initializing...\r\n", 17, HAL_MAX_DELAY););

    init();

    WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t *) "Done initializing.\r\n", 20, HAL_MAX_DELAY););

    vTaskDelete(NULL);
}
