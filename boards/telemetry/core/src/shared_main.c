/** @file shared_main.c
 * @brief General entry point for all telemetry targets
 */

#include <stdbool.h>
#include <string.h>

#include "port.h"
#include "shared_main.h"
#include "LR2021.h"

#define UART_TIMEOUT_MS 100

static void sendDebugMsg(char *str)
{
    if (debug_uart == NULL || str == NULL)
    {
        return;
    }

    HAL_UART_Transmit(debug_uart, str, strlen(str), UART_TIMEOUT_MS);
}

/**
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    sendDebugMsg("Initializing Telemetry Board.\r\n");
    sendDebugMsg("Initializing LR2021.\r\n");

    initRadio();

    while (1)
    {
        __asm__ volatile ("nop");
    };
}
