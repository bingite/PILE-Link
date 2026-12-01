idf_component_register(
    SRCS  "DAP.c"  "JTAG_DP.c" "SW_DP.c" "SWO.c" "DAP_vendor.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_timer
    PRIV_REQUIRES spi_acceleration
)

# 上游 CMSIS-DAP 模板注释中含续行反斜杠，关闭 -Werror=comment
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=comment)
