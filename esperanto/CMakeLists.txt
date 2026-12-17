idf_component_register(SRCS "ble_beacon.c" "esperanto.c" "hci.c" "helpers.c"
                       INCLUDE_DIRS "include"
                       REQUIRES bt esp_phy esp_system nvs_flash)
string(TOUPPER "${IDF_TARGET}" TARGET)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ${TARGET})

if(IDF_TARGET STREQUAL "esp32")
    target_sources(${COMPONENT_LIB} PRIVATE capture.c)
endif()

if(IDF_TARGET STREQUAL "esp32" AND CONFIG_BT_A2DP_ENABLE AND CONFIG_BT_BLE_ENABLED)
    target_sources(${COMPONENT_LIB} PRIVATE speaker.c)
endif()
