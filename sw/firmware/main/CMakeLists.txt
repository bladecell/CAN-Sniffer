file(GLOB SRC_FILES "*.cpp" "src/*.cpp")

idf_component_register(
    SRCS ${SRC_FILES}
    INCLUDE_DIRS "include"
    REQUIRES button can_driver can_raw obd2 obd2_simulator wifi async_web_server sd_card recorder ota esp_http_server freertos
    PRIV_REQUIRES lwip heap mbedtls espcoredump esp_partition esp_app_format esp_driver_gpio esp_adc esp_hw_support esp_pm esp_timer esp_system http_parser espressif__cjson joltwallet__littlefs log nvs_flash
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)

add_custom_target(build_svelte_frontend
    COMMAND bun run build
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../frontend"
    COMMENT "Building Svelte frontend with Bun..."
)

# Web bundle (OTA-11, docs/ota.md): the gzipped UI wrapped by tools/make_web_bundle.py is flashed to www_0 with sequence 1, and
# www_1 gets one erased sector, so a bundle left there by an earlier web update never outranks a fresh flash.
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/include/utilities.h" utilities_h)
string(REGEX MATCH "#define API_VERSION ([0-9]+)" _ "${utilities_h}")
set(web_fw_api "${CMAKE_MATCH_1}")
# The web version is the frontend's own (package.json "version"), independent of the firmware APP_VERSION.
set(web_package_json "${CMAKE_CURRENT_SOURCE_DIR}/../../frontend/package.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${web_package_json}")
file(READ "${web_package_json}" web_package)
string(JSON web_version ERROR_VARIABLE web_version_err GET "${web_package}" version)
if(NOT web_fw_api OR NOT web_version MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "Cannot read API_VERSION from main/include/utilities.h or a X.Y.Z \"version\" from sw/frontend/package.json")
endif()
set(web_tool "${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/make_web_bundle.py")
add_custom_target(web_bundle ALL
    COMMAND ${PYTHON} ${web_tool} bundle "${CMAKE_CURRENT_SOURCE_DIR}/../../frontend/dist/index.html.gz" "${CMAKE_BINARY_DIR}/www_0.bin"
            --project "${CMAKE_PROJECT_NAME}" --version "${web_version}" --fw-api "${web_fw_api}" --seq 1
    COMMAND ${PYTHON} ${web_tool} blank "${CMAKE_BINARY_DIR}/www_1.bin"
    COMMENT "Web bundle www_0.bin (version ${web_version}, firmware API ${web_fw_api})"
)
add_dependencies(web_bundle build_svelte_frontend)
esptool_py_flash_to_partition(flash www_0 "${CMAKE_BINARY_DIR}/www_0.bin")
esptool_py_flash_to_partition(flash www_1 "${CMAKE_BINARY_DIR}/www_1.bin")
add_dependencies(flash web_bundle)

# Read-only defaults (DTC descriptions, PID JSON). Flashed with the app. The writable "userdata" partition has no image.
littlefs_create_partition_image(defaults "../default_storage" FLASH_IN_PROJECT)
