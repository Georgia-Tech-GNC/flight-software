#ifndef ROLLING_WINDOW_H
#define ROLLING_WINDOW_H

#include <stdint.h>

typedef struct RollingWindow {
    float* data;
    uint16_t head;
    uint16_t size;
    uint16_t max_size;
    double sum;
} rolling_window_t;

float rolling_window_push(rolling_window_t* window, float x);

float rolling_window_mean(rolling_window_t* window);

#endif