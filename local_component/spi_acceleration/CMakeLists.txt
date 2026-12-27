idf_component_register(
    SRCS  "spi_acceleration.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_spi esp_driver_gpio esp_hw_support
)
