idf_component_register(
    SRCS
        # lib: 通用算法层 (硬件无关)
        "lib/PID.c" "lib/lowPassFilter.c" "lib/schmitt.c"
        # bsp: 板级驱动层 (ESP32 外设)
        "bsp/motor.c" "bsp/encoder.c" "bsp/track.c" "bsp/debug.c"
        # app: 应用层 (业务逻辑)
        "app/controlLoop.c" "app/main.c"
    INCLUDE_DIRS "." "lib" "bsp" "app")
