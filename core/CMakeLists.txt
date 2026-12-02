# When adding new source files to core, make sure to add those files to this list
set(CORE_SOURCES
    src/example_task.c
    src/init_task.c
    src/shared_main.c
)

# When adding new include's directories to core, make sure to add those files to this list 
set(CORE_INCLUDES
    include/
)

# UART console for bench testing the W25Q flash driver (off in normal builds):
#   cmake --preset fc-h725-dev -DCONSOLE=ON
option(CONSOLE "Build the console task (UART commands for testing drivers/w25q)" OFF)
if(CONSOLE)
    list(APPEND CORE_SOURCES
        src/console/console_task.c
        src/console/console.c
        src/console/cmd.c
        src/console/lfs_app.c
    )
    list(APPEND CORE_INCLUDES include/console/)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CONSOLE)
    message(STATUS "console: ON")
else()
    # Flight logger: writes records to the W25Q. Off with the console, which owns the flash then.
    list(APPEND CORE_SOURCES src/logger_task.c)
endif()

target_sources(${CMAKE_PROJECT_NAME} PUBLIC ${CORE_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CORE_INCLUDES})

# Add all items in $CORE_SOURCES to the list of warning-enabled files
list(TRANSFORM CORE_SOURCES PREPEND "${CMAKE_SOURCE_DIR}/core/")
list(APPEND STRICT_WARNINGS_WHITELIST ${CORE_SOURCES})
set(STRICT_WARNINGS_WHITELIST "${STRICT_WARNINGS_WHITELIST}" PARENT_SCOPE)
