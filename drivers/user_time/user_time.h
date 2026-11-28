#include <stdint.h>

/** Returns microsecond time since startup 
 *
 * This counter is guaranteed to be thread-safe, interrupt-safe, RTOS-safe, etc.,
 * and can be called from anywhere in code, regardless of if the scheduler is active.
 *
 * It is guaranteed that the timer will not wrap around for at least 2^32 microseconds,
 * i.e. for around an hour and a half. As long as the method is called at least once 
 * every hour, the timer value will not wrap around for 2^40 microseconds, 
 * or approximately 305 hours.
 */
uint64_t get_us_time();