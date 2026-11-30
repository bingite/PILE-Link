idf_component_register(SRCS "main.c"
                         "modes.c"
                         "hardware_configuration.c"
                         "usb_dap.c"
                         "usb_ftdi.c"
                         "usb_cdc.c"
                         "usb_config_intf.c"
                    INCLUDE_DIRS "."
                    REQUIRES cherryusb cherryrb cmsis-dap esp_driver_gpio esp_driver_uart esp_driver_ledc esp_hal_gpio
             nvs_flash esp_adc esp_timer esp_system)
