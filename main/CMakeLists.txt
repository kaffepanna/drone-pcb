idf_component_register(SRCS "drone.c"
                    PRIV_REQUIRES spi_flash driver esp_timer bno086 pwm_motor ibus
                    INCLUDE_DIRS "")
