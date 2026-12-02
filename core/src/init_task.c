#include "port.h"
#include "init_task.h"
#include "tasks.h"
#include "FreeRTOS.h"
#include "task.h"
#include "servo.h"

#include <string.h>

#include "w25q.h"
#include "w25q_lfs.h"


#ifndef CONSOLE
#include "logger_task.h"
#endif

/* With the console, the console task mounts the flash itself (lfs_app.c owns
 * the filesystem), so init() leaves it alone. */
#if W25Q_AVAILABLE && !defined(CONSOLE)
lfs_t lfs;
static struct lfs_config lfs_cfg;
#endif

static bool init(void);

servo_t servo_pitch;
servo_t servo_yaw;
rgb_led_t rgb_led;

void init_task(void *_params) {
    UNUSED(_params);

    WITH_UART(debug,
        HAL_UART_Transmit(uart, (uint8_t *) "Initializing...\r\n", 17, HAL_MAX_DELAY);
    );

    if (init()) {
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (uint8_t *) "Done initializing.\r\n", 20, HAL_MAX_DELAY);
        );

#ifdef CONSOLE
        vTaskResume(console_task_handle);   // the console owns the debug UART: example_task stays suspended
#else
        vTaskResume(example_task_handle);
#endif
    } else {
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (uint8_t *) "Failed to initialize.\r\n", 23, HAL_MAX_DELAY);
        );
    }

    vTaskDelete(NULL);
}

bool init(void) {
    if (!servo_init(&servo_pitch,
        &servo_tim,
        servo_pitch_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    )) {
        return false;
    }

    if (!servo_init(&servo_yaw,
        &servo_tim,
        servo_yaw_tim_channel,
        SERVO_TIM_CLK_HZ/(servo_tim.Instance->PSC + 1),
        SERVO_MAX_ANGLE*2.0,
        SERVO_MIN_PULSE_WIDTH_US,
        SERVO_MAX_PULSE_WIDTH_US,
        false
    )) {
        return false;
    }
    
    rgb_led.htim = &rgb_led_tim;
    rgb_led.ch_r = rgb_led_red_tim_channel;
    rgb_led.ch_g = rgb_led_green_tim_channel;
    rgb_led.ch_b = rgb_led_blue_tim_channel;
    rgb_led.inverted = true;

    if (!rgb_led_init(&rgb_led)) {
        return false;
    }
    // A flash problem doesn't fail init: the rocket still flies, just without a log
    int err = w25q_lfs_init(&lfs_cfg);
    if (err == 0) err = lfs_mount(&lfs, &lfs_cfg);
    // Pre-erase the free blocks now (on the pad), so logging almost never waits for an erase.
    // Reads all the free space: a few seconds.
    if (err == 0) err = w25q_lfs_prepare(&lfs, 1, NULL);
    WITH_UART(debug,
        const char *msg = (err == 0) ? "flash: mounted and pre-erased\r\n" : "flash: mount failed, no logging\r\n";
        HAL_UART_Transmit(uart, (const uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
    );
    if (err == 0) {
        logger_start(&lfs);
    }

    return true;
}
