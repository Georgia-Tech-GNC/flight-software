#ifndef GLOBALS_HPP
#define GLOBALS_HPP

#include <cstdint>
#include "freertos.hpp"

extern FreeRTOS::Task<1024> init_task;
extern FreeRTOS::Task<1024> example_task;
extern FreeRTOS::Task<1024> other_task;

extern FreeRTOS::DynamicMessageBuffer<256> dynamic_buffer;
extern FreeRTOS::TypedMessageBuffer<std::uint32_t, 5> typed_buffer;

[[noreturn]] void init_task_entry_point(void *_params);
[[noreturn]] void example_task_entry_point(void *_params);
[[noreturn]] void other_task_entry_point(void *_params);

#endif
