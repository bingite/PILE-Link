idf_component_register(SRCS "dap_engine.c" "wireless_proto.c" "wireless_link.c" "main.c"
                         "modes.c"
                         "hardware_configuration.c"
                         "usb_dap.c"
                         "usb_ftdi.c"
                         "usb_cdc.c"
                         "usb_config_intf.c"
                         "wireless_link.c"
                         "wireless_proto.c"
                         "dap_engine.c"
                    INCLUDE_DIRS "."
                    REQUIRES cherryusb cherryrb cmsis-dap ftdi-mpsse esp_driver_gpio esp_driver_uart esp_driver_ledc esp_hal_gpio
             nvs_flash esp_adc esp_timer esp_system esp_wifi esp_event)
