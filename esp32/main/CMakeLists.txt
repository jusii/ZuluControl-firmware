set(ZC_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)

idf_component_register(
    SRCS
        app_main.cpp
        zc_diag.cpp
        zc_http.cpp
        zc_i2c_slave.cpp
        zc_ota.cpp
        ../core/zc_controller.cpp
        ../core/zc_fwimage.cpp
        ../core/zc_link.cpp
        ${ZC_ROOT}/src/url_decode.cpp
    # generated/ before src/ so a stale src/index_html.h of a Pico build is not used
    INCLUDE_DIRS . ../core ${CMAKE_BINARY_DIR}/generated ${ZC_ROOT}/src
    PRIV_REQUIRES
        app_update
        esp_app_format
        esp_driver_gpio
        esp_driver_i2c
        esp_event
        esp_http_server
        esp_netif
        esp_partition
        esp_timer
        esp_wifi
        hal
        log
        nvs_flash
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-unused-parameter)
