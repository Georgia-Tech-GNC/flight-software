/** @file shared_main.c
 * @brief General entry point for all telemetry targets
 */

#include <stdbool.h>
#include <string.h>

#include "port.h"
#include "shared_main.h"
#include "LR2021.h"

#define UART_TIMEOUT_MS 100

volatile bool rxDoneIsrTriggered = false;

void HAL_EXTI_TriggerCallback(hal_exti_handle_t *hexti, hal_exti_trigger_t trigger)
{
    (void) trigger; // Suppress unused argument warning

    if (hexti == mx_gpio_default_exti2_gethandle())
    {
        rxDoneIsrTriggered = true;
    }
}

static void sendDebugMsg(char *str)
{
    if (debug_uart == NULL || str == NULL)
    {
        return;
    }

    HAL_UART_Transmit(debug_uart, str, strlen(str), UART_TIMEOUT_MS);
}

[[noreturn]] void shared_main(void) {
    sendDebugMsg("Initializing Telemetry Board.\r\n");
    sendDebugMsg("Initializing LR2021.\r\n");

    hal_status_t initRadioRes = initRadio();

    while (initRadioRes != HAL_OK)
    {
        sendDebugMsg("Failed to initialize LR2021. Trying again.\r\n");
        initRadioRes = initRadio();
    }

    while (1)
    {
        if (rxDoneIsrTriggered)
        {
            rxDoneIsrTriggered = false;
            hal_status_t clearRes = clearIrqRadio();

            if (clearRes != HAL_OK)
            {
                sendDebugMsg("Error while clearing IRQ bits on LR2021. Trying again.\r\n");
                rxDoneIsrTriggered = true;
                continue;
            }

            // Fetch and handle received message
        }
    }
}