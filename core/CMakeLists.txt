# When adding new source files to core, make sure to add those files to this list
set(CORE_SOURCES
    src/controller.c
    src/gains.c
    src/init_task.c
    src/lookup_table.c
    src/master_task.c
    src/math_helpers.c
    src/servo_zero.c
    src/shared_main.c
    src/state_estimation.c
    src/logger_task.c
    src/rolling_window.c
    src/packet_encode.c
    src/protocol.c
    src/crc_hash.c
    src/telemetry_task.c
    src/console/console_task.c
    src/console/console.c
    src/console/cmd.c
    src/console/lfs_app.c
)

# When adding new include's directories to core, make sure to add those files to this list 
set(CORE_INCLUDES
    include/
    include/console/
)

target_sources(${CMAKE_PROJECT_NAME} PUBLIC ${CORE_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CORE_INCLUDES})

# Add all items in $CORE_SOURCES to the list of warning-enabled files
list(TRANSFORM CORE_SOURCES PREPEND "${CMAKE_SOURCE_DIR}/core/")
list(APPEND STRICT_WARNINGS_WHITELIST ${CORE_SOURCES})
set(STRICT_WARNINGS_WHITELIST "${STRICT_WARNINGS_WHITELIST}" PARENT_SCOPE)
