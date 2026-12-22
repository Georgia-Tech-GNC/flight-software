# Allows user to select a target board to build. 
# Note that the toolchain directory must also be set in the root CMakePresets.json

set(TARGETS "Nucleo-h723zg" "fc-h725ve")
set(TARGET "unknown" CACHE STRING "Target microcontroller architecture (see ./targets directory for implementations)")
set_property(CACHE TARGET PROPERTY STRINGS ${TARGETS})

if (NOT "${TARGET}" IN_LIST TARGETS)
    list(JOIN TARGETS ", " TARGETS_TEXT)
    message(FATAL_ERROR "Unknown target: '${TARGET}'. Set TARGET to one of: ${TARGETS_TEXT}")
endif()
message("Selected target: ${TARGET}")

set(TARGET_DIR "${CMAKE_CURRENT_SOURCE_DIR}/${TARGET}")

add_subdirectory(${TARGET}/cmake/stm32cubemx)

target_sources(mfc PRIVATE
    ${TARGET_DIR}/Core/Src/port.c
    ${TARGET_DIR}/Core/Src/isr.c
)

# Global properties read by lib/
set_property(GLOBAL PROPERTY FREERTOS_PORT "GCC_ARM_CM7")
set_property(GLOBAL PROPERTY FREERTOS_CONFIG_DIR "${TARGET_DIR}/Core/Inc")
set_property(GLOBAL PROPERTY CMSISCORE "${TARGET_DIR}/Drivers/CMSIS")

add_autogen_platform(mfc "${TARGET_DIR}"
    Core/Inc/port.h
    Core/Src/port.c
    Core/Inc/isr.h
    Core/Src/isr.c
)

# Mark cubemx as a system header to avoid warnings when including it
get_target_property(CUBEMX_INCLUDES stm32cubemx INTERFACE_INCLUDE_DIRECTORIES)
target_include_directories(mfc SYSTEM PRIVATE ${CUBEMX_INCLUDES})
target_link_libraries(mfc stm32cubemx)

