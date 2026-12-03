#include "rolling_window.h"

float rolling_window_push(rolling_window_t* window, float x) {
    if (window->size == ROLLING_WINDOW_SIZE) {
        window->sum -= (double) window->data[window->head];
    } else { ++(window->size); }

    window->sum += (double) x;
    window->data[window->head++] = x;
    if (window->head >= ROLLING_WINDOW_SIZE) { window->head = 0; } 

    return (float)(window->sum / (double)window->size);
}

float rolling_window_mean(rolling_window_t* window) {
    return (float)(window->sum / (double)window->size);
}
