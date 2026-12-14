cmake_minimum_required(VERSION 3.25)
cmake_policy(SET CMP0135 NEW)

################################## CMake Top-Level Project Settings ##################################
set(CMAKE_C_STANDARD 23)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()
message("Build type: " ${CMAKE_BUILD_TYPE})

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(flight-software)
add_executable(${CMAKE_PROJECT_NAME} "")

set(WARNING_FLAGS "-Wall" "-Wextra" "-Wpedantic" "-Wshadow" "-fanalyzer")
list(APPEND WARNING_FLAGS "-Wconversion" "-Wcast-align" "-Wcast-qual" "-Wdouble-promotion" "-Wsign-conversion")
list(APPEND WARNING_FLAGS "-Wformat=2" "-Wundef" "-Wpointer-arith")

set(C_WARNING_FLAGS "-Wstrict-prototypes" "-Wmissing-prototypes")
set(CXX_WARNING_FLAGS "-Wnon-virtual-dtor" "-Woverloaded-virtual" "-Wsuggest-override")
list(APPEND CXX_WARNING_FLAGS "-Wold-style-cast" "-Wzero-as-null-pointer-constant" "-Wextra-semi")
list(APPEND CXX_WARNING_FLAGS "-Wvla" "-Walloca" "-Wextra-semi")

set(STRICT_WARNINGS_WHITELIST) # List of source files where all warnings should be applied

enable_language(C ASM)
set_target_properties(flight-software PROPERTIES INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE) # enable LTO in release mode

########################################## Build Submodules ##########################################
add_subdirectory(targets)
add_subdirectory(core)
add_subdirectory(drivers)
add_subdirectory(lib)
add_subdirectory(tests)

set_property(
    SOURCE ${STRICT_WARNINGS_WHITELIST} APPEND PROPERTY COMPILE_OPTIONS
    ${WARNING_FLAGS}
    "$<$<COMPILE_LANGUAGE:C>:${C_WARNING_FLAGS}>"
    "$<$<COMPILE_LANGUAGE:CXX>:${CXX_WARNING_FLAGS}>"
)

############################################# Build Docs #############################################
find_package(Doxygen)
if(Doxygen_FOUND)
    message(STATUS "Downloading doxygen theme...")
    include(FetchContent)
    FetchContent_Declare(
        doxygen-theme-css
        URL https://github.com/jothepro/doxygen-awesome-css/archive/refs/heads/main.zip
    )
    FetchContent_MakeAvailable(doxygen-theme-css)
    FetchContent_GetProperties(doxygen-theme-css SOURCE_DIR DOXYGEN_THEME_DIR)

    set(DOXYGEN_PROJECT_NAME "Flight Software")
    set(DOXYGEN_GENERATE_HTML YES)
    set(DOXYGEN_EXTRACT_ALL YES)
    set(DOXYGEN_QUIET YES)
    set(DOXYGEN_OPTIMIZE_OUTPUT_FOR_C YES)
    set(DOXYGEN_GENERATE_LATEX NO)
    set(DOXYGEN_WARN_LAYOUT_FILE NO)
    set(DOXYGEN_PREDEFINED
        "INCLUDE_vTaskDelay=1"
        "INCLUDE_xTaskDelayUntil=1"
        "INCLUDE_vTaskDelete=1"
        "INCLUDE_vTaskSuspend=1"
        "INCLUDE_uxTaskPriorityGet=1"
        "INCLUDE_vTaskPrioritySet=1"
        "INCLUDE_xTaskResumeFromISR=1"
        "configUSE_TASK_NOTIFICATIONS=1"
    )
    set(DOXYGEN_HTML_EXTRA_STYLESHEET "${DOXYGEN_THEME_DIR}/doxygen-awesome.css")

    doxygen_add_docs(
        generate_docs
        ${PROJECT_SOURCE_DIR}/core
        ALL
        COMMENT "Generating API documentation with Doxygen"
    )
else()
    message(STATUS "Doxygen not found. Documentation target will not be created.")
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
