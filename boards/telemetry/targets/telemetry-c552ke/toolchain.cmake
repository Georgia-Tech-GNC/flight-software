set(TELEMETRY_CUBEMX_DIR "${CMAKE_CURRENT_LIST_DIR}")

# target.cmake expands ${CMAKE_BUILD_TYPE} unquoted, which fails when it is empty (CMake's internal
# compiler-check projects). CPU flags aren't needed there, so only include it when it's set.
if(CMAKE_BUILD_TYPE)
    include("${TELEMETRY_CUBEMX_DIR}/cmake/target.cmake")
endif()

# The generated toolchain replaces CMAKE_C_FLAGS/CMAKE_CXX_FLAGS instead of appending to them, which
# would drop flags passed on the command line. Keep them.
set(TELEMETRY_USER_C_FLAGS "${CMAKE_C_FLAGS}")
set(TELEMETRY_USER_CXX_FLAGS "${CMAKE_CXX_FLAGS}")

include("${TELEMETRY_CUBEMX_DIR}/cmake/GCC.14.3.1.cmake")

string(APPEND CMAKE_C_FLAGS " ${TELEMETRY_USER_C_FLAGS}")
string(APPEND CMAKE_CXX_FLAGS " ${TELEMETRY_USER_CXX_FLAGS}")

# The generated flags.cmake only adds CPU_FLAGS to the telemetry target. 
# Apply them to the whole build tree so other libraries get the same flags.
list(JOIN CPU_FLAGS " " TELEMETRY_CPU_FLAGS)
foreach(lang C CXX ASM)
    string(APPEND CMAKE_${lang}_FLAGS " ${TELEMETRY_CPU_FLAGS}")
endforeach()
