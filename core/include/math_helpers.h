#ifndef MATH_HELPERS_H
#define MATH_HELPERS_H

#include "arm_math.h"

#ifndef UNUSED
    #define UNUSED(x) ((void)(x))
#endif

#define RAD2DEG(x) ((x) * (180.0f / PI))
#define DEG2RAD(x) ((x) * (PI / 180.0f))

typedef float quaternion_t[4];
typedef float vector3_t[3];

void cross_product_f32(const vector3_t a, const vector3_t b, vector3_t out);

float l2_norm(const float *a, const int block_size);

void normalize_quaternion(quaternion_t a);

void quaternion_to_euler(const quaternion_t q, vector3_t euler);

#endif