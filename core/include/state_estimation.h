#ifndef STATE_ESTIMATION_H
#define STATE_ESTIMATION_H

#include "arm_math.h"
#include "math_helpers.h"
#include <stdbool.h>

typedef struct AltitudeKalmanFilter {
    float32_t altitude;
    float32_t vertical_velocity;
    float32_t covariance[2][2];
    bool initialized;
} altitude_kalman_filter_t;

typedef struct StateEstimate {
    bool have_last_imu_timestep;
    uint64_t last_imu_timestep;
    quaternion_t orientation;
    vector3_t acceleration;
    vector3_t velocity;
    vector3_t position;
} state_estimate_t;

bool altitude_kalman_filter_init(altitude_kalman_filter_t *filter, float32_t altitude_meters);

void altitude_kalman_filter_predict(altitude_kalman_filter_t *filter, float32_t acceleration_z, float32_t dt_seconds);

void altitude_kalman_filter_update(altitude_kalman_filter_t *filter, float32_t altitude_meters);

bool process_imu_packet(
    state_estimate_t *state_estimate,
    altitude_kalman_filter_t *altitude_filter,
    const vector3_t body_acceleration, const vector3_t angular_rate, uint64_t timestep 
);

void process_barometer_packet(
    state_estimate_t *state_estimate,
    altitude_kalman_filter_t *altitude_filter,
    float barometer_altitude
);

#endif