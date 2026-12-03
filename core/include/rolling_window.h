#ifndef ROLLING_WINDOW_H
#define ROLLING_WINDOW_H

#include <stdint.h>

#define ROLLING_WINDOW_SIZE 80

typedef struct RollingWindow {
    float data[ROLLING_WINDOW_SIZE];
    uint16_t head;
    uint16_t size;
    double sum;
} rolling_window_t;

float rolling_window_push(rolling_window_t* window, float x);

float rolling_window_mean(rolling_window_t* window);

#endif