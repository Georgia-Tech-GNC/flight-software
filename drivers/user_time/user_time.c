#include "main.h"
#include "port.h"
#include "user_time.h"

#include <stdatomic.h>

#define OVERFLOW_MASK 0xFF000000
#define TIM_MASK 0x00FFFFFF

// [8 overflow bits] [top 24 timer bits]
static atomic_uint_fast32_t last_time_upper_bits;

uint64_t get_us_time() {
    uint32_t raw_time, upper_bits;
    uint64_t current_time;
    do {
        current_time = 0;
        raw_time = __HAL_TIM_GET_COUNTER(&user_timebase);
        upper_bits = atomic_load(&last_time_upper_bits);
        if ((upper_bits & TIM_MASK) < (current_time >> 8)) { current_time += 0x1000000; }
        current_time += ((upper_bits & OVERFLOW_MASK) << 32) + raw_time;
    } while (!atomic_compare_exchange_weak(&last_time_upper_bits, &upper_bits, (uint32_t)(current_time >> 8)));
    return current_time;
}

