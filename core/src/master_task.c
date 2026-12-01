#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <nanoprintf.h>

#include "globals.h"
#include "cpt9091a.h"
#include "state_estimation.h"
#include "mfc.h"

const TickType_t MASTER_FREQUENCY = pdMS_TO_TICKS(3);

typedef enum FSMState {
    GROUND, ARMED, FAST_ASCENT, CONTROLLED, UNCONTROLLED, PYRO, LANDED, EMERGENCY_STOP
} fsm_state_t;

static fsm_state_t fsm_state;
static TickType_t launch_time, pyro_time;

altitude_kalman_filter_t altitude_filter;
state_estimate_t state_estimate;

static void set_fsm_state(fsm_state_t new_state) {    
    if (new_state == FAST_ASCENT) { launch_time = xTaskGetTickCount(); }
    
    if (new_state == PYRO) { 
        pyro_time = xTaskGetTickCount();
        mfc_pyro1_set(true);
        mfc_pyro2_set(true);
    } else {
        mfc_pyro1_set(false);
        mfc_pyro2_set(false);
    }

    fsm_state = new_state;
}

static TickType_t get_ticks_since_launch() {
    return xTaskGetTickCount() - launch_time;
}

static TickType_t get_ticks_since_pyro_deploy() {
    return xTaskGetTickCount() - pyro_time;
}

static void step_fsm() {
    // For certain states, we intentionally fall through to next case when transitioning to allow
    // for multi-stage transitions immediately if needed
    switch (fsm_state) {
        case GROUND: break;
        case ARMED: 
            if (state_estimate.velocity[2] > 5 && state_estimate.acceleration[2] > 0) {
                set_fsm_state(FAST_ASCENT);
            } { break; }
        case FAST_ASCENT:
            if (get_ticks_since_launch() >= pdMS_TO_TICKS(1000) && state_estimate.position[2] > 1) {
                set_fsm_state(CONTROLLED);
            } else { break; }
        case CONTROLLED:
            // TODO: add failsafe to disable controls if angle is too large?
            if (get_ticks_since_launch() >= pdMS_TO_TICKS(10000)) {
                set_fsm_state(UNCONTROLLED);
            } else { break; }
        case UNCONTROLLED:
            // TODO: add support for detecting apogee as well
            if (get_ticks_since_launch() >= pdMS_TO_TICKS(16000)) {
                set_fsm_state(PYRO);
            }
            break;
        case PYRO:
            if (get_ticks_since_pyro_deploy() > pdMS_TO_TICKS(500)) {
                set_fsm_state(LANDED);
            }
            break;
        case LANDED:
        case EMERGENCY_STOP:
            break;
    }
}

void master_task(void *_params) {
    UNUSED(_params);
    rgb_led_set(&rgb_led, 0, 255, 0);
    
    TickType_t next_loop_time = xTaskGetTickCount();
    // TODO: initialize state estimation and kalman filter

    while (true) {
        lsm6dsv_raw_samples_t samples;
        lsm6dsv_read_fifo(&lsm6dsv, &samples);
        for (int i = 0; i < samples.accel_count; i++) {
            // TODO: timesteps
            process_imu_packet(&state_estimate, &altitude_filter, samples.accel_mps2[i], samples.gyro_rads[i], 0);
        }
        process_barometer_packet(&state_estimate, &altitude_filter, (float)lps25hbtr_get_altitude(&lps25hbtr_data));

        // TODO: read telemetry data to decide when to leave armed state
        
        step_fsm();

        // TODO: run controller + logging
        servo_set_pos(&servo_pitch, 0.0f);
        servo_set_pos(&servo_yaw, 0.0f);

        vTaskDelayUntil(&next_loop_time, MASTER_FREQUENCY);
    }
}