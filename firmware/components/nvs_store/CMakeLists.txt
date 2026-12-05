idf_component_register(
    SRCS "src/nvs_record.c" "src/nvs_store.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES nvs_flash esp_timer
)
