idf_component_register(
    SRCS "main.c" "uart_visca.c" "fram_i2c.c" "persist.c"
    INCLUDE_DIRS "." "../include"
    REQUIRES visca_core fram_store motion_sim driver esp_timer
)
