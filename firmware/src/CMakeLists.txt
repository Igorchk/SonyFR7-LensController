idf_component_register(
    SRCS "main.c" "uart_visca.c" "fram_i2c.c" "persist.c" "stepgen.c" "tmc_uart.c" "as5600.c" "motion_hw.c"
    INCLUDE_DIRS "." "../include"
    REQUIRES visca_core fram_store motion_sim motion_core tmc2209 driver esp_timer
)
