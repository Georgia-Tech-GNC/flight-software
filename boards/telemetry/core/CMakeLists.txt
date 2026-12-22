# When adding new source files to core, make sure to add those files to this list
set(CORE_SOURCES
    src/shared_main.c
)

# When adding new include's directories to core, make sure to add those files to this list
set(CORE_INCLUDES
    include/
)

target_sources(telemetry PUBLIC ${CORE_SOURCES})
target_include_directories(telemetry PRIVATE ${CORE_INCLUDES})

# CubeMX overrides C standard with -std=gnu11, so make sure we build our sources with C23
# Also build with strict warnings
set_property(SOURCE ${CORE_SOURCES} TARGET_DIRECTORY telemetry APPEND PROPERTY COMPILE_OPTIONS -std=gnu23 ${WARNING_FLAGS})
