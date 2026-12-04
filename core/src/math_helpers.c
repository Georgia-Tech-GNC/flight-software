#include "math_helpers.h"

void cross_product_f32(const vector3_t a, const vector3_t b, vector3_t out) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

float l2_norm(const float *a, const int block_size) {
    float accum = 0;
    for (int i = 0; i < block_size; i++) { accum += a[i] * a[i]; }
    return sqrtf(accum);
}

void normalize_quaternion(quaternion_t a) {
    float norm = l2_norm(a, 4);
    if (norm <= 0.0000001f) {
        memcpy(a, (quaternion_t){1.0f, 0.0f, 0.0f, 0.0f}, sizeof(quaternion_t));
    } else {
        for (int i = 0; i < 4; i++) { a[i] /= norm; }
    }
}

void quaternion_to_euler(const quaternion_t q, vector3_t euler) {
    const float w = q[0];
    const float x = q[1];
    const float y = q[2];
    const float z = q[3];

    float roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    float sinp = 2.0f * (w * y - z * x);
    sinp = fminf(1.0f, fmaxf(-1.0f, sinp));

    float pitch = asinf(sinp);
    float yaw = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));

    euler[0] = RAD2DEG(roll);
    euler[1] = RAD2DEG(pitch);
    euler[2] = RAD2DEG(yaw);
}