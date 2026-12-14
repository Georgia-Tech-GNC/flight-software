/** @file shared_main.cpp
 * @brief General entry point for all targets
 */
extern "C" {
    #include "port.h"
    #include "shared_main.h"
    #include "isr.h"
}

#include "freertos.hpp"
#include "globals.hpp"


FreeRTOS::Task<1024> example_task;
FreeRTOS::Task<1024> init_task;
FreeRTOS::Task<1024> other_task;

FreeRTOS::DynamicMessageBuffer<256> dynamic_buffer;
FreeRTOS::TypedMessageBuffer<std::uint32_t, 5> typed_buffer;

/**
 * The main methods of all targets are expected to call this method once they are fully initialized
 */
[[noreturn]] void shared_main(void) {
    const bool example_task_created = example_task.create( example_task_entry_point, "Example", 1);
    const bool init_task_created = init_task.create(init_task_entry_point, "Init", 1);
    const bool other_task_created = other_task.create(other_task_entry_point, "Other", 1);

    const bool buffers_created = dynamic_buffer.create() && typed_buffer.create();

    port_init();

    if (example_task_created && init_task_created && other_task_created && buffers_created) {
        example_task.suspend();
        other_task.suspend();
        vTaskStartScheduler();
    }

    while (true) __NOP(); // No return
}
