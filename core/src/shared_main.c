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

servo_t servo_pitch;
servo_t servo_yaw;

lps25hbtr_data_t lps25hbtr_data;

/** 
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    init_task_handle = xTaskCreateStatic(init_task, "Init", STACK_SIZE, NULL, tskIDLE_PRIORITY, init_task_stack, &init_task_buffer);

    port_init();

    if (init_task_handle) {
        vTaskStartScheduler();
    } else {
        while (true) {
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)"Task creation failed!\r\n", 23, HAL_MAX_DELAY););
            HAL_Delay(250);
        }
    }

    while (true) __asm__ volatile (""); // No return
} 
