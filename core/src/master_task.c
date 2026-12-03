#include "port.h"
#include <FreeRTOS.h>
#include <task.h>
#include <nanoprintf.h>

#include "globals.h"
#include "cpt9091a.h"
#include "state_estimation.h"
#include "mfc.h"
#include "user_time.h"
#include "rolling_window.h"

const TickType_t MASTER_FREQUENCY = pdMS_TO_TICKS(3);

typedef enum FSMState : uint8_t {
    GROUND, ARMED, FAST_ASCENT, CONTROLLED, UNCONTROLLED, PYRO, LANDED, EMERGENCY_STOP
} fsm_state_t;

typedef enum LogType : uint8_t {
    FSM_LOG_DATA = 1
} log_type_t;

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

static void log_fsm_data(float yaw_cmd, float pitch_cmd) {
    uint64_t ts = get_us_time();
    static const size_t packet_size = 3 + 2*sizeof(float) + sizeof(uint64_t);
    uint8_t data[packet_size];
    data[0] = FSM_LOG_DATA;
    data[1] = fsm_state;
    data[2] = (uint8_t)(mfc_pyro1_status() | ((uint8_t)mfc_pyro2_status() << 1));
    memcpy(&data[3], &yaw_cmd, sizeof(float));
    memcpy(&data[7], &pitch_cmd, sizeof(float));
    memcpy(&data[11], &ts, sizeof(uint64_t));
    logger_write(data, packet_size);
}

rolling_window_t roll_yaw, roll_pitch, roll_roll;

void master_task(void *_params) {
    UNUSED(_params);
    rgb_led_set(&rgb_led, 0, 255, 0);
    
    TickType_t next_loop_time = xTaskGetTickCount();

    altitude_kalman_filter_init(&altitude_filter, 0);
    state_estimate.have_last_imu_timestep = false;
    memcpy(&state_estimate.orientation, (quaternion_t){1.0f, 0.0f, 0.0f, 0.0f}, sizeof(quaternion_t));
    memset(&state_estimate.acceleration, 0, sizeof(vector3_t));
    memset(&state_estimate.velocity, 0, sizeof(vector3_t));
    memset(&state_estimate.position, 0, sizeof(vector3_t));

    adis_start_transfer();
    uint32_t adis_invalid_packet_counter = 0;

    for (uint32_t master_tick = 0;; master_tick++) {
        adis_burst_read_t adis_reading;
        size_t xReceivedBytes;
        while (
            (xReceivedBytes = xMessageBufferReceive(adis_rcv_buffer_handle, &adis_reading, sizeof(adis_reading), 0))
             > 0
        ) {
            if (!status_is_ok(adis_reading.imu_status)) { adis_invalid_packet_counter++; }
            else {
                const vector3_t accel = {adis_reading.accel_x, adis_reading.accel_y, adis_reading.accel_z};
                const vector3_t omega = {DEG2RAD(adis_reading.gyro_x), DEG2RAD(adis_reading.gyro_y), DEG2RAD(adis_reading.gyro_z)};
                rolling_window_push(&roll_yaw, adis_reading.gyro_x);
                rolling_window_push(&roll_pitch, adis_reading.gyro_y);
                rolling_window_push(&roll_roll, adis_reading.gyro_z);
                process_imu_packet(&state_estimate, &altitude_filter, accel, omega, adis_reading.time);

                logger_write(&adis_reading, sizeof(adis_burst_read_t));
                logger_write(&adis_reading, sizeof(adis_burst_read_t));
            }
        } 
        // process_barometer_packet(&state_estimate, &altitude_filter, (float)lps25hbtr_get_altitude(&lps25hbtr_data));

        // TODO: read telemetry data to decide when to leave armed state

        step_fsm();

        // TODO: run controller
        servo_set_pos(&servo_pitch, 0.0f);
        servo_set_pos(&servo_yaw, 0.0f);
        if (fsm_state != EMERGENCY_STOP) {
            log_fsm_data(0.0f, 0.0f);
        }
        
        vTaskDelayUntil(&next_loop_time, MASTER_FREQUENCY);
    }
}