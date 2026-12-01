/** @file shared_main.c
 * @brief General entry point for all targets
 */

#include "port.h"
#include "shared_main.h"
#include "FreeRTOS.h"
#include "isr.h"
#include "task.h"
#include "globals.h"

#define STACK_SIZE 1024

StaticTask_t init_task_buffer;
StackType_t init_task_stack[STACK_SIZE];
TaskHandle_t init_task_handle;

StaticTask_t master_task_buffer;
StackType_t master_task_stack[STACK_SIZE];
TaskHandle_t master_task_handle;

servo_t servo_pitch;
servo_t servo_yaw;

lps25hbtr_data_t lps25hbtr_data;
lsm6dsv_t lsm6dsv;

rgb_led_t rgb_led;

/** 
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    init_task_handle = xTaskCreateStatic(init_task, "init", STACK_SIZE, NULL, 10, init_task_stack, &init_task_buffer);
    master_task_handle = xTaskCreateStatic(master_task, "main", STACK_SIZE, NULL, 5, master_task_stack, &master_task_buffer);
    
    port_init();

    if (init_task_handle && master_task_handle) {
        vTaskSuspend(master_task_handle);
        vTaskStartScheduler();
    } else {
        if (rgb_led_enabled) { rgb_led_set(&rgb_led, 255, 0, 0); }
        while (true) {
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)"Task creation failed!\r\n", 23, HAL_MAX_DELAY););
            HAL_Delay(250);
        }
    }

    while (true) __asm__ volatile (""); // No return
} 
