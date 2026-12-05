idf_component_register(
    SRCS "src/motion_core.c" "src/calib.c" "src/motion_ctrl.c"
    INCLUDE_DIRS "include"
    REQUIRES visca_core
)
