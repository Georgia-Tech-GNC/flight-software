#include <stdint.h>
#include <string.h>
#include <arm_math.h>

#include "controls.h"
#include "gain_schedule.h"

#ifndef UNUSED
    #define UNUSED(x) ((void)(x))
#endif


static void cross_product_f32(const vector3_t a, const vector3_t b, vector3_t out) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static float l2_norm(const float *a, const int block_size) {
    float accum = 0;
    for (int i = 0; i < block_size; i++) { accum += a[i] * a[i]; }
    return sqrtf(accum);
}

static void get_reference(const uint64_t current_time, quaternion_t q_ref, vector3_t omega_ref) {
    UNUSED(current_time);
    memcpy(q_ref, (quaternion_t){0.7071f, 0.0f, -0.7071f, 0.0f}, sizeof(quaternion_t));
    memcpy(omega_ref, (vector3_t){0.0f, 0.0f, 0.0f}, sizeof(vector3_t));
}

static void quaternion_rotate(const quaternion_t q, const vector3_t v, vector3_t out) {
    // t = 2.0 * cross(qv, v);
    vector3_t t; cross_product_f32(&q[1], v, t); arm_scale_f32(t, 2, t, 3);

    // out = cross(qv, t); t *= qw
    cross_product_f32(&q[1], t, out);
    arm_scale_f32(t, q[0], t, 3);
    
    // out += v + t
    arm_add_f32(out, v, out, 3);
    arm_add_f32(out, t, out, 3);
}

static void get_error(const quaternion_t attitude, const quaternion_t q_ref_raw, vector3_t out) {
    // q_cur, q_ref = normalize(attitude), normalize(q_ref_raw); q_cur_inv = q_cur^-1
    quaternion_t q_cur; arm_quaternion_normalize_f32(attitude, q_cur, 1);
    quaternion_t q_ref; arm_quaternion_normalize_f32(q_ref_raw, q_ref, 1);
    quaternion_t q_cur_inv = {q_cur[0], -q_cur[1], -q_cur[2], -q_cur[3]};

    // Get current/desired unit vectors
    vector3_t vb = {1.0f, 0.0f, 0.0f};
    vector3_t v_curr; quaternion_rotate(q_cur, vb, v_curr);
    vector3_t v_desired; quaternion_rotate(q_ref, vb, v_desired);

    // q_err = {1 + dot(v_curr, v_desired), cross(v_curr, v_desired)}
    quaternion_t q_err;
    arm_dot_prod_f32(v_curr, v_desired, 3, &q_err[0]);
    cross_product_f32(v_curr, v_desired, &q_err[1]);
    q_err[0] += 1.0f;

    // Normalize q_err
    float norm = l2_norm(q_err, 4);
    if (norm < 1e-12f) { memcpy(q_err, (quaternion_t){0.0f, 0.0f, 1.0f, 0.0f}, sizeof(quaternion_t)); }
    else               { arm_scale_f32(q_err, 1 / norm, q_err, 4); }

    // Rotate global error into body frame
    quaternion_rotate(q_cur_inv, &q_err[1], out); 
    arm_scale_f32(out, 2, out, 3);
}

void get_control(
    const quaternion_t attitude, const vector3_t omega, 
    const float current_cum_velocity, const uint64_t current_time, 
    vector3_t out
) {
    gains_t gain;
    get_interpolated_gains(current_cum_velocity, &gain); // TODO: convert to radians

    quaternion_t q_ref; vector3_t d_omega, error;
    get_reference(current_time, q_ref, d_omega);
    get_error(attitude, q_ref, error);
    arm_sub_f32(omega, d_omega, d_omega, 3);

    memcpy(out, (vector3_t){
        0.0f,
        RAD2DEG(gain.kp * error[1] - gain.kd*d_omega[1]),
        RAD2DEG(gain.kp * error[2] + gain.kd*d_omega[2])
    }, sizeof(vector3_t));
}