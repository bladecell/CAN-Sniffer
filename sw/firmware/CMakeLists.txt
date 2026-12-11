# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# App descriptor version = the newest fw-vX.Y.Z tag, shown as vX.Y.Z (docs/ota.md, Releases). Web tags (web-v*) never count.
if(NOT DEFINED PROJECT_VER)
    execute_process(COMMAND git describe --always --tags --dirty --match "fw-v*"
                    WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}"
                    OUTPUT_VARIABLE fw_describe OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE fw_describe_rc)
    if(fw_describe_rc EQUAL 0 AND fw_describe)
        string(REGEX REPLACE "^fw-" "" PROJECT_VER "${fw_describe}")
    endif()
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(CAN-Sniffer)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)