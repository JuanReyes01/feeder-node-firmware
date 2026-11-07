idf_component_register(SRCS "trap_calibration.c"
                       INCLUDE_DIRS "."
                       REQUIRES trap_cycle
                       PRIV_REQUIRES nvs_flash)
