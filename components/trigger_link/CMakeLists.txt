idf_component_register(SRCS "trigger_link.c"
                       INCLUDE_DIRS "."
                       REQUIRES link_frame esp_wifi
                       PRIV_REQUIRES nvs_flash esp_netif esp_event esp_timer)
