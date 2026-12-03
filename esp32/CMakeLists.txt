# ZuluControl-firmware for the Seeed XIAO ESP32-S3 and ESP32-C3 (ESP-IDF 5.5)
#
#   cd esp32 && idf.py build
#
# The web pages are those of the Pico build: resources/ and
# src/index_html.in, read here and left untouched.

cmake_minimum_required(VERSION 3.16)

set(ZC_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)

set(RESOURCE_FILES
    ${ZC_ROOT}/resources/control.html
    ${ZC_ROOT}/resources/fw_upgrade.html
    ${ZC_ROOT}/resources/slimselect.css
    ${ZC_ROOT}/resources/slimselect.js
    ${ZC_ROOT}/resources/control.js
    ${ZC_ROOT}/resources/version.js
    ${ZC_ROOT}/resources/style.css
)

foreach(f IN LISTS RESOURCE_FILES)
    get_filename_component(name ${f} NAME)
    string(REPLACE "." "_" var ${name})
    string(TOUPPER ${var} var)
    file(READ ${f} ${var}_CONTENT)
endforeach()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${RESOURCE_FILES})
configure_file(
    ${ZC_ROOT}/src/index_html.in
    ${CMAKE_BINARY_DIR}/generated/index_html.h
    @ONLY
)

execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE FW_GITHASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE GIT_RESULT
    ERROR_QUIET
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

if(GIT_RESULT EQUAL 0)
    idf_build_set_property(COMPILE_DEFINITIONS "FW_GITHASH=\"${FW_GITHASH}\"" APPEND)
endif()

project(zulucontrol)
