# Includes the appropriate board's build tree based on the user-selected BOARD variable.

set(BOARDS "mfc" "telemetry")
set(BOARD "" CACHE STRING "Board to build (see ./boards)")
set_property(CACHE BOARD PROPERTY STRINGS ${BOARDS})

# Each board creates an executable target named after it, which lib/ links to
if(NOT BOARD IN_LIST BOARDS)
    list(JOIN BOARDS ", " BOARDS_TEXT)
    message(FATAL_ERROR "Unknown board: '${BOARD}'. Configure with a preset (cmake --list-presets), "
                        "or set BOARD to one of: ${BOARDS_TEXT}")
endif()

add_subdirectory(${BOARD})
