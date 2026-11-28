#ifndef CONTROLS_H
#define CONTROLS_H

#include <stdint.h>

#define RAD2DEG(x) ((x) * (180.0f / PI))

typedef float quaternion_t[4];
typedef float vector3_t[3];

void get_control(
    const quaternion_t attitude, const vector3_t omega, 
    const float current_cum_velocity, const uint64_t current_time, 
    vector3_t out
);

#endif