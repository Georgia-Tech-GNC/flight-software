extern "C" {
    #include "port.h"
    #include "isr.h"
    #include "nanoprintf.h"
}

#include <cstdint>
#include "freertos.hpp"
#include <chrono>
using namespace std::chrono_literals;

#include "globals.hpp"

void example_task_entry_point(void* _params) {
    UNUSED(_params);

    std::uint32_t counter = 0;
    char dummy_buffer[16] { 0 };

    while (true) {
        WITH_UART(debug,
            HAL_UART_Transmit(uart, reinterpret_cast<const std::uint8_t*>("Hello, world!\r\n"), 15, HAL_MAX_DELAY);
        );

        typed_buffer.send(counter, 0ms);
        dynamic_buffer.send(std::span{dummy_buffer}.subspan(1, counter % 12 + 1), 0ms);
        other_task.notify_give<1>();

        FreeRTOS::this_task::delay(300ms);

        counter++;
    }
}

void other_task_entry_point(void* _params) {
    UNUSED(_params);

    std::uint32_t number = 0;
    char shared_buffer[256] { 0 };

    while (true) {
        if (FreeRTOS::this_task::notify_take<1>(FreeRTOS::NotifyTakeMode::DecrementOnExit, 2s) == 0) {
            WITH_UART(debug,
                HAL_UART_Transmit(uart, reinterpret_cast<const std::uint8_t*>("No notification :(\r\n"), 20, HAL_MAX_DELAY);
            );
        } else {
            std::uint32_t incoming_packet;
            if (typed_buffer.receive(incoming_packet, 1ms)) {
                number = incoming_packet;
            }

            number += dynamic_buffer.receive(std::span{shared_buffer}, 1ms);

            std::uint16_t sz = static_cast<std::uint16_t>(npf_snprintf(shared_buffer, 256, "My favorite number: %lu\r\n", number));
            WITH_UART(debug,
                HAL_UART_Transmit(uart, reinterpret_cast<const std::uint8_t*>(shared_buffer), sz, HAL_MAX_DELAY);
            );
        }
    }
}

