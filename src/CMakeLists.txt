idf_component_register(SRCS "main.c"
                            "../apps/reader/main.c"
                            "../apps/release/main.c"
                            "../apps/gateway/main.c"
                            "../apps/calibrate/main.c"
                            "../apps/featherwing_check/main.c"
                            "../apps/bench_check/main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_ledc
                                     esp_driver_i2c esp_driver_spi esp_driver_sdspi
                                     sdmmc fatfs esp_timer nvs_flash rfid_frame link_frame
                                     trigger_link cobs station_proto status_led button_debounce
                                     pending_capture peer_liveness trap_cycle pcf8523 sd_record
                                     reads_batch target_list gateway_route
                                     servo_pwm local_trap trap_calibration hello_announce node_identity esp_app_format
                                     esp_wifi esp_netif esp_event)
