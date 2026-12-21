idf_component_register(SRCS "water_main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES display mpu6050 water driver esp_timer log)
