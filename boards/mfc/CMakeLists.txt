add_executable(mfc "")
set_target_properties(mfc PROPERTIES LINKER_LANGUAGE C)

add_subdirectory(core)
add_subdirectory(drivers)
add_subdirectory(targets)
