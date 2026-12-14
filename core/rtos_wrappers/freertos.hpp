/**
 * @file freertos.hpp
 * @brief Entry point for the C++ FreeRTOS wrappers.
 */

#ifndef RTOS_WRAPPERS_FREERTOS_HPP
#define RTOS_WRAPPERS_FREERTOS_HPP

#include "FreeRTOS.h"

#if (configSUPPORT_STATIC_ALLOCATION != 1)
    #error "C++ FreeRTOS wrappers require configSUPPORT_STATIC_ALLOCATION to be enabled"
#endif

#include "task.hpp"

#if !defined(configUSE_STREAM_BUFFERS) || configUSE_STREAM_BUFFERS == 1
    #include "message_buffer.hpp"
    #include "stream_buffer.hpp"
#endif


#endif  // RTOS_WRAPPERS_FREERTOS_HPP
