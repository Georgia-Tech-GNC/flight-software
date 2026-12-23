find_program(UV_EXECUTABLE uv REQUIRED)

# Creates the autogen_platform target, which runs codegen.py on target_dir before every build of board.
# Any extra arguments are the generated files (relative to target_dir) that board compiles or includes.
function(add_autogen_platform board target_dir)
    list(TRANSFORM ARGN PREPEND "${target_dir}/" OUTPUT_VARIABLE GENERATED_FILES)

    add_custom_target(autogen_platform
        COMMAND ${UV_EXECUTABLE} run --project "${CMAKE_SOURCE_DIR}"
            python "${CMAKE_SOURCE_DIR}/scripts/codegen/codegen.py" "${target_dir}"
        BYPRODUCTS ${GENERATED_FILES}
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        COMMENT "Autogenerating platform..."
        VERBATIM
    )
    add_dependencies(${board} autogen_platform)
endfunction()
