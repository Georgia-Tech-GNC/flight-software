#ifndef TASKS_H
#define TASKS_H

#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t example_task_handle;
extern TaskHandle_t init_task_handle; 

extern TaskHandle_t logger_task_handle;
extern TaskHandle_t console_task_handle;

#endif
