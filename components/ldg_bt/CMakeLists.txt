idf_component_register(
    SRCS "ldg_bt.c" "ldg_config.c" "ldg_uart.c" "ldg_ble.c" "ldg_ble_central.c" "ldg_spp.c" "ldg_at.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    REQUIRES driver nvs_flash bt esp_driver_uart esp_driver_gpio)
