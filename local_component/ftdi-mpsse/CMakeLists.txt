idf_component_register(
    SRCS "ftdi_mpsse.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_timer
    PRIV_REQUIRES cherryrb
)
