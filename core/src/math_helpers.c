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