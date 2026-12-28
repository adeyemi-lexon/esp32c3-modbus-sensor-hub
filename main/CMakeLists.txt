idf_component_register(
    SRCS "app_main.c" "modbus_rtu.c" "registers.c" "flow.c" "onewire_ds18b20.c" "ads1115.c" "settings.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_driver_uart esp_driver_gpio esp_driver_i2c nvs_flash esp_timer)
