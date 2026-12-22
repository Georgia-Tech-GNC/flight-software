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

target_sources(mfc PUBLIC ${CORE_SOURCES})
target_include_directories(mfc PRIVATE ${CORE_INCLUDES})

# Build our own code with strict warnings.
set_property(SOURCE ${CORE_SOURCES} TARGET_DIRECTORY mfc APPEND PROPERTY COMPILE_OPTIONS ${WARNING_FLAGS})
