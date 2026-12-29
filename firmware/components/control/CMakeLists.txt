idf_component_register(SRCS "balance.c" "battery_check.c" "command.c" "gyro_offset.c" "motor_pwm.c" "pid.c" "robot.c"
                            "runaway_check.c" "speed_est.c" "stall_check.c" "telemetry.c" "wheel_check.c"
                       INCLUDE_DIRS "include"
                       REQUIRES fusion)

# No fused multiply-add contraction, so results match the host build and the Python reference.
target_compile_options(${COMPONENT_LIB} PRIVATE -ffp-contract=off)
