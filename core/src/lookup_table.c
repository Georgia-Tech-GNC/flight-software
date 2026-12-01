#include <stdint.h>
#include <string.h>

#include "gain_schedule.h"

void get_interpolated_gains(const float current_cum_velocity, gains_t* out) {
    if (current_cum_velocity <= gain_schedule[0].cum_velocity) { 
        memcpy(out, &gain_schedule[0], sizeof(gains_t));
        return;
    } else if (current_cum_velocity >= gain_schedule[TOTAL_GAINS-1].cum_velocity) { 
        memcpy(out, &gain_schedule[TOTAL_GAINS - 1], sizeof(gains_t));
        return;
    }

    int upper_idx = 1; 
    for (; upper_idx < TOTAL_GAINS && gain_schedule[upper_idx].cum_velocity <= current_cum_velocity; upper_idx++);
    int lower_idx = upper_idx - 1;
    float lambda = (current_cum_velocity - gain_schedule[lower_idx].cum_velocity) / 
        (gain_schedule[upper_idx].cum_velocity - gain_schedule[lower_idx].cum_velocity);
    
    *out = (gains_t){
        .cum_velocity = current_cum_velocity,
        .kp = (1 - lambda) * gain_schedule[lower_idx].kp + lambda * gain_schedule[upper_idx].kp,
        .ki = (1 - lambda) * gain_schedule[lower_idx].ki + lambda * gain_schedule[upper_idx].ki,
        .kd = (1 - lambda) * gain_schedule[lower_idx].kd + lambda * gain_schedule[upper_idx].kd,
    };
}
