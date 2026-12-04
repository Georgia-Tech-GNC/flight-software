/** @file shared_main.c
 * @brief General entry point for all targets
 */

#include "port.h"
#include "shared_main.h"
#include "logger_task.h"
#include "console_task.h"
#include "FreeRTOS.h"
#include "isr.h"
#include "task.h"
#include "globals.h"
#include "user_time.h"
#include "telemetry_task.h"

#include "mfc.h"

#define STACK_SIZE 1024

StaticTask_t init_task_buffer;
StackType_t init_task_stack[STACK_SIZE];
TaskHandle_t init_task_handle;

StaticTask_t logger_task_buffer;
StackType_t logger_task_stack[LOGGER_STACK_SIZE];
TaskHandle_t logger_task_handle;

StaticTask_t console_task_buffer;
StackType_t console_task_stack[CONSOLE_STACK_SIZE];
TaskHandle_t console_task_handle;

StaticTask_t master_task_buffer;
StackType_t master_task_stack[STACK_SIZE];
TaskHandle_t master_task_handle;

StaticTask_t telemetry_task_buffer;
StackType_t telemetry_task_stack[STACK_SIZE];
TaskHandle_t telemetry_task_handle;

#define ADIS_RCV_BUFFER_SIZE 512
MessageBufferHandle_t adis_rcv_buffer_handle;
uint8_t adis_rcv_buffer_storage_area[ADIS_RCV_BUFFER_SIZE];
StaticMessageBuffer_t adis_rcv_buffer;


#define TELEMETRY_TX_BUFFER_SIZE 512
static uint8_t telemetry_tx_buffer_storage_area[TELEMETRY_TX_BUFFER_SIZE];
StaticStreamBuffer_t telemetry_tx_buffer;
StreamBufferHandle_t telemetry_tx_buffer_handle;

#define TELEMETRY_CMD_BUFFER_SIZE 16
static uint8_t telemetry_cmd_buffer_storage_area[TELEMETRY_CMD_BUFFER_SIZE];
StaticStreamBuffer_t telemetry_cmd_buffer;
StreamBufferHandle_t telemetry_cmd_buffer_handle;



#ifdef SERVO_ZEROING_MODE
    StaticTask_t servo_zero_task_buffer;
    StackType_t servo_zero_task_stack[STACK_SIZE];
    TaskHandle_t servo_zero_task_handle;
#endif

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
    logger_task_handle = xTaskCreateStatic(logger_task, "Logger", LOGGER_STACK_SIZE, NULL, tskIDLE_PRIORITY + 2, logger_task_stack, &logger_task_buffer);
    console_task_handle = xTaskCreateStatic(console_task, "Console", CONSOLE_STACK_SIZE, NULL, tskIDLE_PRIORITY + 1, console_task_stack, &console_task_buffer);
    telemetry_task_handle = xTaskCreateStatic(telemetry_task, "Telemetry", STACK_SIZE, NULL, tskIDLE_PRIORITY + 3, telemetry_task_stack, &telemetry_task_buffer);

    adis_rcv_buffer_handle = xMessageBufferCreateStatic(ADIS_RCV_BUFFER_SIZE, adis_rcv_buffer_storage_area, &adis_rcv_buffer);

    telemetry_tx_buffer_handle = xStreamBufferCreateStatic(TELEMETRY_TX_BUFFER_SIZE, 1, telemetry_tx_buffer_storage_area, &telemetry_tx_buffer);
    telemetry_cmd_buffer_handle = xStreamBufferCreateStatic(TELEMETRY_CMD_BUFFER_SIZE, 1, telemetry_cmd_buffer_storage_area, &telemetry_cmd_buffer);


    logger_init();
    
#ifdef SERVO_ZEROING_MODE
    servo_zero_task_handle = xTaskCreateStatic(servo_zero_task, "zero", STACK_SIZE, NULL, 9, servo_zero_task_stack, &servo_zero_task_buffer);
#endif

    port_init();

    if (init_task_handle && master_task_handle && adis_rcv_buffer_handle && telemetry_tx_buffer_handle && telemetry_cmd_buffer_handle
#ifdef SERVO_ZEROING_MODE
        && servo_zero_task_handle
#endif
    ) {
        vTaskSuspend(master_task_handle);
        vTaskSuspend(logger_task_handle);
        vTaskSuspend(console_task_handle);
#ifdef SERVO_ZEROING_MODE
        vTaskSuspend(servo_zero_task_handle);
#endif
        vTaskStartScheduler();
    } else {
        if (rgb_led_enabled) { rgb_led_set(&rgb_led, 255, 0, 0); }
        while (true) {
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)"Task creation failed!\r\n", 23, HAL_MAX_DELAY););
            delay_ms(250);
        }
    }

    while (true) { __NOP(); } // No return
} 

[[noreturn]] void vApplicationStackOverflowHook( TaskHandle_t xTask, char * pcTaskName ) {
    UNUSED(xTask);
    UNUSED(pcTaskName);

    taskDISABLE_INTERRUPTS();
    if (rgb_led_enabled) { rgb_led_set(&rgb_led, 255, 105, 180); }
    while (true) { __NOP(); }
}
