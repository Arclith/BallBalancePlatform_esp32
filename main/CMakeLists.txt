idf_component_register(SRCS "main.c" "application/my_ov7670.c"
                    INCLUDE_DIRS "." "application"
                    PRIV_REQUIRES driver esp32-camera)