/** @file shared_main.c
 * @brief General entry point for all telemetry targets
 */

#include <stdbool.h>

#include "shared_main.h"

/**
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    while (true) __asm__ volatile (""); // No return
}
