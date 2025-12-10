idf_component_register(SRCS "bno086.c"
                            "sh2-main/sh2.c"
                            "sh2-main/shtp.c"
                            "sh2-main/euler.c"
                            "sh2-main/sh2_SensorValue.c"
                            "sh2-main/sh2_util.c"
                    PRIV_REQUIRES esp_timer driver
                    INCLUDE_DIRS "include" "sh2-main")
