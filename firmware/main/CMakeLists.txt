idf_component_register(
    SRCS
        "main.cpp"
        "BlockController.cpp"
        "MCP23018.cpp"
    INCLUDE_DIRS
        "."
    REQUIRES
        nvs_flash
        spiffs
        driver
        esp_adc
        esp_timer
        esp_event
        freertos
        openmrn
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -std=gnu++17
    -Wno-unused-parameter
)
