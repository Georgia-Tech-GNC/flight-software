#include "state_estimation.h"
#include "arm_math.h"
#include "math_helpers.h"

#define BAROMETER_MEASUREMENT_VARIANCE 4.0f
#define ACCELERATION_NOISE_VARIANCE 4.0f

bool altitude_kalman_filter_init(altitude_kalman_filter_t *filter, float32_t altitude_meters) {
    if (filter == NULL) { return false; }
    filter->initialized = false;
    if (!isfinite(altitude_meters)) { return false; }
    filter->altitude = altitude_meters;
    filter->vertical_velocity = 0.0f;
    filter->covariance[0][0] = BAROMETER_MEASUREMENT_VARIANCE;
    filter->covariance[0][1] = 0.0f;
    filter->covariance[1][0] = 0.0f;
    filter->covariance[1][1] = 10.0f;
    filter->initialized = true;
    return true;
}

void altitude_kalman_filter_predict(altitude_kalman_filter_t *filter, float32_t acceleration_z, float32_t dt_seconds) {
    if (filter == NULL || !filter->initialized || !isfinite(acceleration_z) || !isfinite(dt_seconds) || dt_seconds <= 0.0f) {
        return;
    }
    float32_t dt_squared = dt_seconds * dt_seconds;
    float32_t dt_cubed = dt_squared * dt_seconds;
    float32_t dt_fourth = dt_cubed * dt_seconds;
    float32_t old_p00 = filter->covariance[0][0];
    float32_t old_p01 = filter->covariance[0][1];
    float32_t old_p10 = filter->covariance[1][0];
    float32_t old_p11 = filter->covariance[1][1];

    filter->altitude += filter->vertical_velocity * dt_seconds + 0.5f * acceleration_z * dt_squared;
    filter->vertical_velocity += acceleration_z * dt_seconds;
    filter->covariance[0][0] = old_p00 + dt_seconds * (old_p01 + old_p10) + dt_squared * old_p11 +
                               ACCELERATION_NOISE_VARIANCE * dt_fourth * 0.25f;
    filter->covariance[0][1] = old_p01 + dt_seconds * old_p11 + ACCELERATION_NOISE_VARIANCE * dt_cubed * 0.5f;
    filter->covariance[1][0] = old_p10 + dt_seconds * old_p11 + ACCELERATION_NOISE_VARIANCE * dt_cubed * 0.5f;
    filter->covariance[1][1] = old_p11 + ACCELERATION_NOISE_VARIANCE * dt_squared;
}

void altitude_kalman_filter_update(altitude_kalman_filter_t *filter, float32_t altitude_meters) {
    if (filter == NULL || !isfinite(altitude_meters)) { return; }
    if (!filter->initialized) {
        altitude_kalman_filter_init(filter, altitude_meters);
        return;
    }

    float32_t innovation = altitude_meters - filter->altitude;
    float32_t innovation_variance = filter->covariance[0][0] + BAROMETER_MEASUREMENT_VARIANCE;
    float32_t gain_altitude = filter->covariance[0][0] / innovation_variance;
    float32_t gain_velocity = filter->covariance[1][0] / innovation_variance;
    float32_t old_p00 = filter->covariance[0][0];
    float32_t old_p01 = filter->covariance[0][1];

    filter->altitude += gain_altitude * innovation;
    filter->vertical_velocity += gain_velocity * innovation;
    filter->covariance[0][0] = (1.0f - gain_altitude) * old_p00;
    filter->covariance[0][1] = (1.0f - gain_altitude) * old_p01;
    filter->covariance[1][0] = filter->covariance[1][0] - gain_velocity * old_p00;
    filter->covariance[1][1] = filter->covariance[1][1] - gain_velocity * old_p01;
}

static void rotate_vector(const quaternion_t orientation, const vector3_t vector, vector3_t out) {
    float32_t rotation_data[9];
    float32_t rotated_data[3];
    arm_matrix_instance_f32 rotation_matrix;

    arm_quaternion2rotation_f32(orientation, rotation_data, 1);
    arm_mat_init_f32(&rotation_matrix, 3, 3, rotation_data);
    arm_mat_vec_mult_f32(&rotation_matrix, vector, rotated_data);
    
    static_assert(sizeof(vector3_t) == sizeof(float_t) * 3);
    memcpy(out, rotated_data, sizeof(float_t) * 3);
}

static void update_orientation_and_acceleration(
    const vector3_t body_acceleration, const vector3_t angular_rate, const float32_t dt_seconds,
    state_estimate_t* estimate
) {
    quaternion_t angular_quat = { 0.0f, angular_rate[0], angular_rate[1], angular_rate[2] };
    quaternion_t derivative;
    arm_quaternion_product_single_f32(estimate->orientation, angular_quat, derivative);
    for (size_t index = 0; index < 4; index++) {
        estimate->orientation[index] += 0.5f * derivative[index] * dt_seconds;
    }
    normalize_quaternion(estimate->orientation);
    rotate_vector(estimate->orientation, body_acceleration, estimate->acceleration);
    estimate->acceleration[2] += 9.81f; // Gravity offset
}

bool process_imu_packet(
    state_estimate_t *state_estimate,
    altitude_kalman_filter_t *altitude_filter,
    const vector3_t body_acceleration, const vector3_t angular_rate, float timestep 
) {
    if (state_estimate == NULL || altitude_filter == NULL) { return false; }
    if (!state_estimate->have_last_imu_timestep) {
        state_estimate->last_imu_timestep = timestep;
        state_estimate->have_last_imu_timestep = true;
        update_orientation_and_acceleration(body_acceleration, angular_rate, 0.0f, state_estimate);
        return true;
    }
    if (timestep <= state_estimate->last_imu_timestep) { return false; }
    float32_t dt_seconds = (float32_t)(timestep - state_estimate->last_imu_timestep) * 0.001f;
    if (!isfinite(dt_seconds) || dt_seconds <= 0.0f) { return false; }
    state_estimate->last_imu_timestep = timestep;

    update_orientation_and_acceleration(body_acceleration, angular_rate, dt_seconds, state_estimate);

    vector3_t calculated_velocity = {
        state_estimate->acceleration[0] * dt_seconds + state_estimate->velocity[0],
        state_estimate->acceleration[1] * dt_seconds + state_estimate->velocity[1],
        state_estimate->acceleration[2] * dt_seconds + state_estimate->velocity[2],
    };

    for (int i = 0; i < 2; i++) {
        state_estimate->position[i] += 
            state_estimate->velocity[i] * dt_seconds + 0.5f * state_estimate->acceleration[i] * dt_seconds * dt_seconds;
        state_estimate->velocity[i] = calculated_velocity[i];   
    }

    if (altitude_filter->initialized) {
        altitude_kalman_filter_predict(altitude_filter, state_estimate->acceleration[2] + 9.81f, dt_seconds);
        state_estimate->position[2] = altitude_filter->altitude;
        state_estimate->velocity[2] = altitude_filter->vertical_velocity;
    } else {
        state_estimate->position[2] += state_estimate->velocity[2] * dt_seconds +
            0.5f * state_estimate->acceleration[2] * dt_seconds * dt_seconds;
        state_estimate->velocity[2] = calculated_velocity[2];
    }
    return true;
}

void process_barometer_packet(
    state_estimate_t *state_estimate,
    altitude_kalman_filter_t *altitude_filter,
    float barometer_altitude
) {
    if (state_estimate == NULL || altitude_filter == NULL) { return; }
    if (!isfinite(barometer_altitude)) { return; }

    if (!altitude_filter->initialized) {
        // Preserve the IMU velocity accumulated before the first altitude fix.
        altitude_kalman_filter_init(altitude_filter, barometer_altitude);
        altitude_filter->vertical_velocity = state_estimate->velocity[2];
    } else {
        altitude_kalman_filter_update(altitude_filter, barometer_altitude);
    }
    state_estimate->position[2] = altitude_filter->altitude;
    state_estimate->velocity[2] = altitude_filter->vertical_velocity;
}