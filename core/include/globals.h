#ifndef TASKS_H
#define TASKS_H

#include "FreeRTOS.h"
#include "task.h"

#include "servo.h"
#include "lps25hbtr.h"
#include "rgb_led.h"
#include "lsm6dsv.h"

//****************************** TASK HANDLES AND METHODS ******************************//
extern TaskHandle_t init_task_handle;
extern TaskHandle_t master_task_handle;

void init_task(void *_params);
void master_task(void *_params);

//************************************ PERIPHERALS ************************************//
extern servo_t servo_pitch;
extern servo_t servo_yaw;

extern lps25hbtr_data_t lps25hbtr_data;
extern lsm6dsv_t lsm6dsv;

extern rgb_led_t rgb_led;

// We want to use the LED to indicate init status,
// so we have a separate flag here to check if it is enabled yet
// This doesn't need to be atomic because it is only every written by the init task anyway
extern volatile bool rgb_led_enabled; 


#endif
