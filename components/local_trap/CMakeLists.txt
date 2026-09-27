idf_component_register(SRCS "local_trap.c"
                       INCLUDE_DIRS "."
                       REQUIRES trap_cycle station_proto status_led)
