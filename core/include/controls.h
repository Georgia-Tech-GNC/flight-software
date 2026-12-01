#ifndef CONTROLS_H
#define CONTROLS_H

#include <stdint.h>
#include "math_helpers.h"

void get_control(
    const quaternion_t attitude, const vector3_t omega, 
    const float current_cum_velocity, const uint64_t current_time, 
    vector3_t out
);

#endif