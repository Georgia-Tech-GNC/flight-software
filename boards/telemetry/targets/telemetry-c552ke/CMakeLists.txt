# file-format: 1.0.0
cmake_minimum_required(VERSION 3.30)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

include(cmake/target.cmake)

add_executable(telemetry)
include(cmake/files.cmake)
include(cmake/flags.cmake)
include(cmake/components.cmake)

# Stubs to be able to add compiler flag overrides, e.g. -Os
target_sources(telemetry PRIVATE
  # Add additional source files here
)

target_include_directories(telemetry PUBLIC
  # Add additional include directories here
)

target_compile_definitions(telemetry PUBLIC
  # Add additional defined symbols here
)

target_compile_options(telemetry PUBLIC
  # Add additional compiler flags here
)

target_link_options(telemetry PUBLIC
  # Add additional linker flags here
)

target_link_directories(telemetry PUBLIC
  # Add additional linker search directories here
)

target_link_libraries(telemetry PUBLIC
  # Add additional linker libraries here
)
