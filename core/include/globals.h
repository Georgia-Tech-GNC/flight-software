#ifndef TASKS_H
#define TASKS_H

#include "FreeRTOS.h"
#include "task.h"

#include "servo.h"
#include "lps25hbtr.h"

//****************************** TASK HANDLES AND METHODS ******************************//
extern TaskHandle_t init_task_handle;

void init_task(void *_params);

//************************************ PERIPHERALS ************************************//
extern servo_t servo_pitch;
extern servo_t servo_yaw;

extern lps25hbtr_data_t lps25hbtr_data;


#endif
