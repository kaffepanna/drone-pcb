idf_component_register(SRCS "hello_world_main.c"
                            "sh2-main/sh2.c"
                            "sh2-main/shtp.c"
                            "sh2-main/euler.c"
                            "sh2-main/sh2_SensorValue.c"
                    PRIV_REQUIRES spi_flash driver esp_timer
                    INCLUDE_DIRS "" "sh2-main")
