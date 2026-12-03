#include "main.h"
#include "port.h"
#include "user_time.h"

#include <stdatomic.h>

uint64_t get_us_time() {
    uint64_t time;
    do {
        time = (uint64_t)__HAL_TIM_GET_COUNTER(&user_timebase_high) << 32;
        time |= __HAL_TIM_GET_COUNTER(&user_timebase_low);
    } while ((time >> 32) != __HAL_TIM_GET_COUNTER(&user_timebase_high));
    return time;
}

void delay_us(uint64_t us) {
    uint64_t exit_time = get_us_time() + us;
    while (get_us_time() < exit_time) { __NOP(); }
}

void delay_ms(uint64_t ms) {
    delay_us(ms * 1'000);
}

void delay_sec(uint64_t sec) {
    delay_us(sec * 1'000'000);
}
