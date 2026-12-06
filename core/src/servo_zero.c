#include "port.h"
#include "main.h"
#include <FreeRTOS.h>
#include <task.h>

#include "globals.h"
#include "nanoprintf.h"
#include "string.h"

#ifdef SERVO_ZEROING_MODE

#define ASCII_ART_SIZE 1155
static const char ascii_art[ASCII_ART_SIZE] = "  _______ _            _____                         _ _ _     _      \r\n" \
    " |__   __| |          |_   _|                       | (_) |   | |     \r\n"                                \
    "   | |  | |__   ___    | |  _ __   ___ _ __ ___  __| |_| |__ | | ___  \r\n"                                \
    "   | |  | '_ \\ / _ \\   | | | '_ \\ / __| '__/ _ \\/ _` | | '_ \\| |/ _ \\ \r\n"                          \
    "   | |  | | | |  __/  _| |_| | | | (__| | |  __/ (_| | | |_) | |  __/ \r\n"                                \
    "  _|_|_ |_| |_|\\___| |_____|_| |_|\\___|_|  \\___|\\__,_|_|_.__/|_|\\___| \r\n"                           \
    " / ____| \\ | |/ ____|  / ____|                                        \r\n"                               \
    "| |  __|  \\| | |      | (___   ___ _ ____   _____                     \r\n"                               \
    "| | |_ | . ` | |       \\___ \\ / _ \\ '__\\ \\ / / _ \\                    \r\n"                          \
    "| |__| | |\\  | |____   ____) |  __/ |   \\ V / (_) |                   \r\n"                              \
    " \\_____|_| \\_|\\_____| |_____/ \\___|_|    \\_/ \\___/                    \r\n"                          \
    "|___  /                                                               \r\n"                                \
    "/ / ___ _ __ ___ ______ ___ _ __                                      \r\n"                                \
    "  / / / _ \\ '__/ _ \\______/ _ \\ '__|                                  \r\n"                             \
    " / /_|  __/ | | (_) |    |  __/ |                                     \r\n"                                \
    "/_____\\___|_|  \\___/      \\___|_|                                     \r\n\r\n";

#define SERVO_ZERO_COMMAND_SIZE 16U
#define SERVO_ZERO_MIN_PULSE_US 800    // 1300U
#define SERVO_ZERO_MAX_PULSE_US 2190U  // 1700U

static bool read_command(char *command, size_t command_size) {
    size_t command_length = 0U;
    bool command_overflow = false;

    while (true) {
        uint8_t byte = 0U;
        HAL_StatusTypeDef status = HAL_ERROR;

        WITH_UART(debug,
            status = HAL_UART_Receive(uart, &byte, 1U, HAL_MAX_DELAY);
        );

        if (status != HAL_OK) { return false; }

        if (byte == (uint8_t)'\r' || byte == (uint8_t)'\n') {
            if (command_length == 0U && !command_overflow) { continue; }
            command[command_length] = '\0';
            return !command_overflow;
        }

        if (command_length + 1U < command_size) {
            command[command_length] = (char)byte;
            command_length++;
        } else {
            command_overflow = true;
        }
    }
}

static bool parse_command(const char *command, char *axis, uint16_t *pulse_us) {
    if (strcmp(command, "offoff") == 0) {
        servo_disable(&servo_yaw);
        servo_disable(&servo_pitch);
        WITH_UART(debug,
            HAL_UART_Transmit(uart, (const uint8_t*)"SERVOS STOPPED!!!\r\n", 19, HAL_MAX_DELAY);
        );
        while (true) { __NOP(); }
    }

    if ((command[0] != 'p' && command[0] != 'y') || command[1] != ' ') { return false; }

    uint32_t parsed_pulse_us = 0U;
    size_t index = 2U;

    if (command[index] == '\0') { return false; }

    while (command[index] != '\0') {
        if (command[index] < '0' || command[index] > '9') { return false; }

        parsed_pulse_us = parsed_pulse_us * 10U + (uint32_t)(command[index] - '0');
        if (parsed_pulse_us > SERVO_ZERO_MAX_PULSE_US) { return false; }

        index++;
    }

    if (parsed_pulse_us < SERVO_ZERO_MIN_PULSE_US) { return false; }

    *axis = command[0];
    *pulse_us = (uint16_t)parsed_pulse_us;
    return true;
}

void servo_zero_task(void *_params) {
    UNUSED(_params);

    WITH_UART(debug,
        HAL_UART_Transmit(uart, (const uint8_t*)ascii_art, ASCII_ART_SIZE - 1, HAL_MAX_DELAY);
        HAL_UART_Transmit(
            uart, (const uint8_t*)"Enter \"y XXX\" or \"p XXX\" to move the corresponding servo.\r\n", 
           57, HAL_MAX_DELAY
        );
    );

    while (true) {
        char command[SERVO_ZERO_COMMAND_SIZE];
        char axis = '\0';
        uint16_t pulse_us = 0U;

        if (!read_command(command, sizeof(command)) || !parse_command(command, &axis, &pulse_us)) {
            continue;
        }

        char buff[256];
        uint16_t sz = (uint16_t)npf_snprintf(buff, 256, "Moved servo %c to %d!\r\n", axis, pulse_us);
        if (axis == 'y') {
            servo_set_pulse_us(&servo_yaw, pulse_us);
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)buff, sz, HAL_MAX_DELAY););
        } else if (axis == 'p') {
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)buff, sz, HAL_MAX_DELAY););
            servo_set_pulse_us(&servo_pitch, pulse_us);
        }
    }
}

#endif
