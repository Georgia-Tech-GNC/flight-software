/** @file shared_main.c
 * @brief General entry point for all telemetry targets
 */

#include <stdbool.h>
#include <string.h>

#include "port.h"
#include "shared_main.h"

static void sendDebugMsg(char *str)
{
    HAL_UART_Transmit(debug_uart, str, strlen(str), HAL_MAX_DELAY);
}

/**
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    sendDebugMsg("Initializing Telemetry Board.\r\n");

    if (HAL_FDCAN_Start(mfc_can) == HAL_OK) {
        sendDebugMsg("Telemetry board initialized.\r\n");
    } else {
        sendDebugMsg("Telemetry board failed to initialize.\r\n");
    }

    while (1)
    {

    };
}
