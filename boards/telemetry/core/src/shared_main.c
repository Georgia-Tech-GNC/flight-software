/** @file shared_main.c
 * @brief General entry point for all telemetry targets
 */

#include <stdbool.h>

#include "port.h"
#include "shared_main.h"

/**
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    HAL_UART_Transmit(debug_uart, "Initializing...\r\n", 17, HAL_MAX_DELAY);

    if (HAL_FDCAN_Start(mfc_can) == HAL_OK) {
        HAL_UART_Transmit(debug_uart, "Done initializing.\r\n", 20, HAL_MAX_DELAY);
    } else {
        HAL_UART_Transmit(debug_uart, "Failed to initialize.\r\n", 23, HAL_MAX_DELAY);
    }

    while (true) __asm__ volatile (""); // No return
}
