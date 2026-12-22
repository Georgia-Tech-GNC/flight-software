# file-format: 1.0.0
if(CMAKE_BUILD_TYPE STREQUAL "debug_GCC_STM32C552KET6")
  target_sources(telemetry PRIVATE main.c main.h)
endif()
