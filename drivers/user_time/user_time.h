#include <stdint.h>

/** Returns microsecond time since startup 
 *
 * This counter is guaranteed to be thread-safe, interrupt-safe, RTOS-safe, etc.,
 * and can be called from anywhere in code, regardless of if the scheduler is active.
 *
 * The maximum time before loopback depends on the configuration of timers. Assuming 
 * that the lower timer has 32 bits and the upper timer has 16 bits, this timer will
 * work for around 2^48 microseconds, or almost 9 years, before overflowing.
 */
uint64_t get_us_time();

/** Delays for a specified number of microseconds. 
 * Unlike HAL_Delay, this method is not reliant on interrupts 
 * and can therefore be called from any location regardless of interrupts are enabled.
 */
void delay_us(uint64_t us);

/** Delays for a specified number of milliseconds. 
 * Unlike HAL_Delay, this method is not reliant on interrupts 
 * and can therefore be called from any location regardless of interrupts are enabled.
 */
void delay_ms(uint64_t ms);

/** Delays for a specified number of seconds. 
 * Unlike HAL_Delay, this method is not reliant on interrupts 
 * and can therefore be called from any location regardless of interrupts are enabled.
 */
void delay_sec(uint64_t sec);