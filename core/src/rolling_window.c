#include "rolling_window.h"

float rolling_window_push(rolling_window_t* window, float x) {
    if (window->size == window->max_size) {
        window->sum -= (double) window->data[window->head];
    } else { ++(window->size); }

    window->sum += (double) x;
    window->data[window->head++] = x;
    if (window->head >= window->max_size) { window->head = 0; } 

    return rolling_window_mean(window);
}

float rolling_window_mean(rolling_window_t* window) {
    if (window->size == 0) { return 0.0f; }
    return (float)(window->sum / (double)window->size);
}
