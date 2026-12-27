idf_component_register(SRCS "terminal.c" "ble_kbd.c" "esp_hid_gap.c" "wifi_mgr.c" "eth_mgr.c" "ssh_cli.c" "vt100.c" "font_cjk_mono_12.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_app_format esp_board_manager esp_lcd esp_driver_ledc esp_driver_gpio esp_timer esp_lvgl_port lvgl bt nvs_flash esp_hid esp_event esp_wifi esp_eth esp_netif lwip libssh)
