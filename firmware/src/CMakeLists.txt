idf_component_register(
    SRCS "main.c" "uart_visca.c" "i2c_bus.c" "stepgen.c" "tmc_uart.c" "as5600.c" "motion_hw.c"
    INCLUDE_DIRS "." "../include"
    REQUIRES visca_core nvs_store motion_sim motion_core tmc2209 driver esp_timer
)
