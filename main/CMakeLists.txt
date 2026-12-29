idf_component_register(SRCS "main.c" "capture.c" "cc1101.c" "decode.c" "network.c"
                            "packet.c" "status_led.c" "sweep.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_timer
                                     esp_wifi esp_netif esp_event nvs_flash mqtt)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)
