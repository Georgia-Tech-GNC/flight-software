#ifndef GAIN_SCHEDULE_H
#define GAIN_SCHEDULE_H

typedef struct Gains {
    float cum_velocity;
    float kp, ki, kd;
} gains_t;

#define TOTAL_GAINS 51
extern const gains_t gain_schedule[TOTAL_GAINS];

void get_interpolated_gains(const float current_cum_velocity, gains_t* out);

#endif