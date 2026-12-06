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
#include "colors.h"
#include "protocol.h"
#include "packet_encode.h"
#include "telemetry_task.h"

const TickType_t MASTER_FREQUENCY = pdMS_TO_TICKS(3);

typedef enum FSMState : uint8_t {
    GROUND = 0, ARMED = 1, ASCENT = 2, PYRO = 3, LANDED = 4, EMERGENCY_STOP = 5
} fsm_state_t;

typedef enum LogType : uint8_t {
    FSM_LOG_DATA = 1, ADIS_LOG_DATA = 2, LPS25HBTR_ALTITUDE_DATA = 3,
    LSM6DSV_LOG_DATA = 4
} log_type_t;

static fsm_state_t fsm_state;
static TickType_t launch_time = 0xFFFFFFFF, pyro_time;

altitude_kalman_filter_t altitude_filter;
state_estimate_t state_estimate;

int64_t lfs_free_space;

static float max_alt = 0;
static uint16_t num_valid_deploy_readings = 0;

static void set_fsm_state(fsm_state_t new_state) {    
    if (new_state == ASCENT) { 
        num_valid_deploy_readings = 0;
        launch_time = xTaskGetTickCount(); 
    }

    if (new_state == EMERGENCY_STOP) {
        servo_disable(&servo_yaw);
        servo_disable(&servo_pitch);
    }

    if (new_state == PYRO) {
        cpt9091a_play_square(1, 4000);
    } else {
        cpt9091a_play_square(0, 4000);
    }
    
    if (new_state == PYRO) { 
        pyro_time = xTaskGetTickCount();
        mfc_pyro1_set(true);
        mfc_pyro2_set(true);
    } else {
        mfc_pyro1_set(false);
        mfc_pyro2_set(false);
    }

    switch (new_state) {
        case GROUND:
            rgb_led_set(&rgb_led, OLIVE);
            break;
        case ARMED:
            rgb_led_set(&rgb_led, YELLOW);
            break;
        case ASCENT:
            rgb_led_set(&rgb_led, BLUE);
            break;
        case PYRO:
            rgb_led_set(&rgb_led, ORANGE);
            break;
        case LANDED:
            rgb_led_set(&rgb_led, WHITE);
            break;
        case EMERGENCY_STOP:
            rgb_led_set(&rgb_led, HOT_PINK);
            break;
    }

    fsm_state = new_state;
}

static TickType_t get_ticks_since_launch() {
    if (launch_time == 0xFFFFFFFF) { return 0; }
    return xTaskGetTickCount() - launch_time;
}

static TickType_t get_ticks_since_pyro_deploy() {
    return xTaskGetTickCount() - pyro_time;
}

static void step_fsm(float accel, float alt) {
    if (alt > max_alt) {
        max_alt = alt;
    }
    
    switch (fsm_state) {
        case GROUND: break;
        case ARMED: 
            if (accel > 9) {
                set_fsm_state(ASCENT);
            }
            break;
        case ASCENT:
            if (get_ticks_since_launch() >= pdMS_TO_TICKS(14300) && alt < max_alt - 5) {
                num_valid_deploy_readings++;
            }
        
            if (num_valid_deploy_readings >= 60 || get_ticks_since_launch() >= pdMS_TO_TICKS(15400)) {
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
    lfs_free_space -= packet_size;
}

static void log_adis_packet(const adis_burst_read_t* adis_packet) {
    uint8_t data[35];
    data[0] = ADIS_LOG_DATA;
    memcpy(data + 1, &adis_packet->accel_x, sizeof(float));
    memcpy(data + 5, &adis_packet->accel_y, sizeof(float));
    memcpy(data + 9, &adis_packet->accel_z, sizeof(float));
    memcpy(data + 13, &adis_packet->gyro_x, sizeof(float));
    memcpy(data + 17, &adis_packet->gyro_y, sizeof(float));
    memcpy(data + 21, &adis_packet->gyro_z, sizeof(float));
    memcpy(data + 25, &adis_packet->imu_status, sizeof(uint16_t));
    memcpy(data + 27, &adis_packet->time, sizeof(uint64_t));
    logger_write(data, 35);
    lfs_free_space -= 35;
}

static void log_lps25hbtr_data(float alt) {
    uint64_t ts = get_us_time();
    static const size_t packet_size = sizeof(log_type_t) + sizeof(float) + sizeof(uint64_t);
    uint8_t data[packet_size];
    data[0] = LPS25HBTR_ALTITUDE_DATA;
    memcpy(&data[1], &alt, sizeof(float));
    memcpy(&data[5], &ts, sizeof(uint64_t));
    logger_write(data, packet_size);
    lfs_free_space -= packet_size;
}

/* float lsm_time_buff[100];
rolling_window_t lsm_read_time = { .data = lsm_time_buff, .head = 0, .max_size = 100, .size = 0, .sum = 0};

float lsm_ax[100], lsm_ay[100], lsm_az[100], lsm_wx[100], lsm_wy[100], lsm_wz[100], lsm_time[100];
rolling_window_t rlsm_ax = { .data = lsm_ax, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_ay = { .data = lsm_ay, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_az = { .data = lsm_az, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_wx = { .data = lsm_wx, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_wy = { .data = lsm_wy, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_wz = { .data = lsm_wz, .head = 0, .max_size = 100, .size = 0, .sum = 0 }; 
rolling_window_t rlsm_t = {.data = lsm_time, .head = 0, .max_size = 100, .size = 0, .sum = 0};
*/

// One LSM6DSV FIFO sample: gyro (rad/s), accel (m/s^2), sensor timestamp (s)
static void log_lsm6dsv_sample(const lsm6dsv_raw_samples_t *raw, uint16_t i, bool no_write) {
    static const size_t packet_size = 1 + 7*sizeof(float);
    uint8_t data[packet_size];
    data[0] = LSM6DSV_LOG_DATA;
    memcpy(&data[1], raw->gyro_rads[i], 3*sizeof(float));
    memcpy(&data[13], raw->accel_mps2[i], 3*sizeof(float));
    memcpy(&data[25], &raw->timestamp[i], sizeof(float));
    /*rolling_window_push(&rlsm_wx, raw->gyro_rads[i][0]);
    rolling_window_push(&rlsm_wy, raw->gyro_rads[i][1]);
    rolling_window_push(&rlsm_wz, raw->gyro_rads[i][2]);
    rolling_window_push(&rlsm_ax, raw->accel_mps2[i][0]);
    rolling_window_push(&rlsm_ay, raw->accel_mps2[i][1]);
    rolling_window_push(&rlsm_az, raw->accel_mps2[i][2]);
    rolling_window_push(&rlsm_t, raw->timestamp[i]); */
    if (!no_write) { 
        logger_write(data, packet_size); 
        lfs_free_space -= packet_size;
    }
}

// Reads everything in the LSM6DSV FIFO and logs each sample, oldest first.
static void log_lsm6dsv_fifo(bool no_write) {
    static lsm6dsv_raw_samples_t raw;   // ~1.8 KB, too big for the stack
    if (!lsm6dsv_read_fifo(&lsm6dsv, &raw)) { return; }
    uint16_t n = raw.gyro_count;
    if (raw.accel_count < n) { n = raw.accel_count; }
    if (raw.timestamp_count < n) { n = raw.timestamp_count; }
    for (uint16_t i = 0; i < n; i++) {
        log_lsm6dsv_sample(&raw, i, no_write);
    }
}

float yaw_buff[2000], pitch_buff[2000], roll_buff[2000];
rolling_window_t roll_yaw = { .data = yaw_buff, .head = 0, .max_size = 2000, .size = 0, .sum = 0 }; 
rolling_window_t roll_pitch = { .data = pitch_buff, .head = 0, .max_size = 2000, .size = 0, .sum = 0 }; 
rolling_window_t roll_roll = { .data = roll_buff, .head = 0, .max_size = 2000, .size = 0, .sum = 0 }; 

float accel_x_buff[100], accel_y_buff[100], accel_z_buff[100];
rolling_window_t roll_ax = { .data = accel_x_buff, .head = 0, .max_size = 100, .size = 0, .sum = 0};
rolling_window_t roll_ay = { .data = accel_y_buff, .head = 0, .max_size = 100, .size = 0, .sum = 0};
rolling_window_t roll_az = { .data = accel_z_buff, .head = 0, .max_size = 100, .size = 0, .sum = 0};

float alt_buff[12];
rolling_window_t roll_alt = { .data = alt_buff, .head = 0, .max_size = 12, .size = 0, .sum = 0 };

TickType_t prev_alt_read_time = 0;
const TickType_t alt_read_period = 40; // 25Hz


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
    
    lps25hbtr_set_reference(&lps25hbtr_data);

    lfs_free_space = get_free_lfs_space();

    for (uint32_t master_tick = 0;; master_tick++) {
        //uint64_t start_time = get_us_time();

        adis_burst_read_t adis_reading;
        size_t xReceivedBytes;
        while (
            (xReceivedBytes = xMessageBufferReceive(adis_rcv_buffer_handle, &adis_reading, sizeof(adis_reading), 0))
             > 0
        ) {
            if (!status_is_ok(adis_reading.imu_status)) { adis_invalid_packet_counter++; }
            else {
                rolling_window_push(&roll_yaw, adis_reading.gyro_x);
                rolling_window_push(&roll_pitch, adis_reading.gyro_y);
                rolling_window_push(&roll_roll, adis_reading.gyro_z);
                rolling_window_push(&roll_ax, -adis_reading.accel_x);
                rolling_window_push(&roll_ay, adis_reading.accel_y - 9.81f);
                rolling_window_push(&roll_az, -adis_reading.accel_z);

                if (fsm_state != GROUND) {
                    const vector3_t accel = {
                        adis_reading.accel_x,
                        adis_reading.accel_y,
                        adis_reading.accel_z
                    };
                    const vector3_t omega = {
                        DEG2RAD(adis_reading.gyro_x), // - rolling_window_mean(&roll_yaw),
                        DEG2RAD(adis_reading.gyro_y), // - rolling_window_mean(&roll_pitch),
                        DEG2RAD(adis_reading.gyro_z)  // - rolling_window_mean(&roll_roll)
                    };
                    process_imu_packet(&state_estimate, &altitude_filter, accel, omega, adis_reading.time);
                    log_adis_packet(&adis_reading);
                }
            }
        } 

        log_lsm6dsv_fifo(fsm_state == GROUND && (master_tick % 256) != 0);
        
        TickType_t cur_time = xTaskGetTickCount();
        if (cur_time - prev_alt_read_time >= alt_read_period) {
            float alt = (float)lps25hbtr_get_altitude(&lps25hbtr_data);
            rolling_window_push(&roll_alt, alt);
            
            if (fsm_state != GROUND || (master_tick % 256) == 0) { log_lps25hbtr_data(alt); }

            prev_alt_read_time = cur_time;
        }


        uint8_t recv_cmd;
        while (xStreamBufferReceive(telemetry_cmd_buffer_handle, &recv_cmd, 1, 0) == 1) {
            switch (recv_cmd) {
                case PING_ROCKET_COMMAND_ID: break; // NO-OP
                case ARM_COMMAND_ID:
                    set_fsm_state(ARMED);
                    break;
                case DEPLOY_PYRO_COMMAND_ID:
                    set_fsm_state(PYRO);
                    break;
                case ESTOP_COMMAND_ID:
                    set_fsm_state(EMERGENCY_STOP);
                    break;
            } 
        }
        step_fsm(rolling_window_mean(&roll_ay), rolling_window_mean(&roll_alt));

        // TODO: run controller
        if (fsm_state != EMERGENCY_STOP) {
            servo_set_pos(&servo_pitch, 0.0f);
            servo_set_pos(&servo_yaw, 0.0f);
        }
        if (fsm_state != GROUND || (master_tick % 256) == 0) { log_fsm_data(0.0f, 0.0f); }
        
        /*if (master_tick % 100 == 0) {
            char buff[256];
            //vector3_t euler; quaternion_to_euler(state_estimate.orientation, euler);
            uint16_t sz = (uint16_t)npf_snprintf(
                buff, 256, "STATE: %f | %f %f %f | %f %f %f | %f\r\n",
                rolling_window_mean(&lsm_read_time),
                rolling_window_mean(&rlsm_ax), 
                rolling_window_mean(&rlsm_ay), 
                rolling_window_mean(&rlsm_az), 
                rolling_window_mean(&rlsm_wx), 
                rolling_window_mean(&rlsm_wy), 
                rolling_window_mean(&rlsm_wz),
                rolling_window_mean(&rlsm_t) 
            );
            WITH_UART(debug, HAL_UART_Transmit(uart, (uint8_t*)buff, sz, HAL_MAX_DELAY));
        }*/

        if (master_tick % 64 == 0) {
            struct RocketState rocket_state = {
                .time_since_launch = get_ticks_since_launch(),
                .altitude = rolling_window_mean(&roll_alt),
                .accel_x = rolling_window_mean(&roll_ax),
                .accel_y = rolling_window_mean(&roll_ay),
                .accel_z = rolling_window_mean(&roll_az),
                .omega_x = rolling_window_mean(&roll_yaw),
                .omega_y = rolling_window_mean(&roll_pitch),
                .omega_z = rolling_window_mean(&roll_roll),
                .pyro_status_1 = (uint8_t)((((uint8_t)mfc_pyro1_status()) << 2) | (uint8_t)mfc_pyro2_status()),
                .pyro_status_2 = (uint8_t)(mfc_get_metrics().battery_volts * 10),
                .state = fsm_state,
                .free_space = lfs_free_space,
                .timestamp = (int64_t)get_us_time()
            };
            uint8_t payload_buffer[55], packet_buffer[63];
            RocketState_encode(&rocket_state, payload_buffer);
            generate_packet(payload_buffer, 55, packet_buffer, ROCKETSTATE_MSG_ID);
            // Only whole packets: a partial write would be dropped by the telemetry task anyway
            if (xStreamBufferSpacesAvailable(telemetry_tx_buffer_handle) >= sizeof packet_buffer) {
                xStreamBufferSend(telemetry_tx_buffer_handle, packet_buffer, sizeof packet_buffer, 0);
            }
        }

        //uint64_t end_time = get_us_time();
        //rolling_window_push(&lsm_read_time, (float) (end_time - start_time));

        vTaskDelayUntil(&next_loop_time, MASTER_FREQUENCY);
    }
}
