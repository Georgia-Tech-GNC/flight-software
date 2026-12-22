# Allows user to select a target board to build.
# Note that the toolchain file must also be set in the root CMakePresets.json

set(TARGETS "telemetry-c552ke")
set(TARGET "unknown" CACHE STRING "Target microcontroller architecture (see ./targets directory for implementations)")
set_property(CACHE TARGET PROPERTY STRINGS ${TARGETS})

if (NOT "${TARGET}" IN_LIST TARGETS)
    list(JOIN TARGETS ", " TARGETS_TEXT)
    message(FATAL_ERROR "Unknown target: '${TARGET}'. Set TARGET to one of: ${TARGETS_TEXT}")
endif()
message("Selected target: ${TARGET}")

set(TARGET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/${TARGET}")

add_subdirectory(${TARGET})

# Mark cubemx as a system header to avoid warnings when including it
get_target_property(CUBEMX_INCLUDES telemetry INCLUDE_DIRECTORIES)
target_include_directories(telemetry SYSTEM PRIVATE ${CUBEMX_INCLUDES})

add_autogen_platform(telemetry "${TARGET_DIR}" port.h)

# Global properties read by lib/
set_property(GLOBAL PROPERTY CMSISCORE "${TARGET_DIR}/arch/cmsis/CMSIS/Core")
