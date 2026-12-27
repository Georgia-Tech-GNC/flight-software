# When adding new source files to drivers, make sure to add those files to this list
set(DRIVER_SOURCES
  LR2021/LR2021.c
)

# When adding new include's directories to drivers, make sure to add those files to this list
set(DRIVER_INCLUDES
  LR2021/
)

target_sources(telemetry PUBLIC ${DRIVER_SOURCES})
target_include_directories(telemetry PRIVATE ${DRIVER_INCLUDES})

# CubeMX overrides C standard with -std=gnu11, so make sure we build our sources with C23
# Also build with strict warnings
set_property(SOURCE ${DRIVER_SOURCES} TARGET_DIRECTORY telemetry APPEND PROPERTY COMPILE_OPTIONS -std=gnu23 ${WARNING_FLAGS})
