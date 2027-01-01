#pragma once
#include "climb_config.h"
/* 主工程开启四麦轮遥控。首次测试架空，主拨杆下档。 */
#ifndef WHEEL_BENCH
#define WHEEL_BENCH 0
#endif
#if WHEEL_BENCH
#define ROBOT_OUTPUT_ENABLE 1
#define WHEEL_ENABLE 1
#else
#define ROBOT_OUTPUT_ENABLE 1
#define WHEEL_ENABLE 1
#endif
#define SHOOT_ENABLE (!WHEEL_BENCH)
#define TRACK_ENABLE (!WHEEL_BENCH)
#define LIFT_ENABLE (!WHEEL_BENCH)
#define GIMBAL_ENABLE (!WHEEL_BENCH)
#define FOLLOW_ENABLE (WHEEL_ENABLE && GIMBAL_ENABLE && !WHEEL_BENCH)
#define IMU_Z_SIGN 1 /* 实车核对 Z 轴方向 */
/* 云台联动沿用现有麦轮 PID、滤波和速度配置。 */
#define STANDARD_CHASSIS (WHEEL_ENABLE && !WHEEL_BENCH)
#if STANDARD_CHASSIS
#define DBUS_TIMEOUT_MS 30u
#define MOTOR_TIMEOUT_MS 10u
#define DBUS_ONLINE_MS 40u
#define MOTOR_ONLINE_MS 10u
#define CHASSIS_TASK_INIT_TIME 357u
#else
#define DBUS_TIMEOUT_MS 60u
#define MOTOR_TIMEOUT_MS 12u
#endif
#define LIFT_MAX_ECD_STEP 3000 /* 单帧允许最大转子计数差，按转速与回传周期复核 */
#define MAX_MOTOR_TEMP_C 70u
#define RC_DEADBAND 25
#define RC_RANGE 660.0f
/* 正方向约定为 Yaw 向左，Pitch 向上。符号同时用于编码器、转速和输出。 */
#define GIMBAL_YAW_DIR 1
#define GIMBAL_PITCH_DIR 1
#define MOTOR_DIRECTIONS {1, 1, 1, 1, TRACK_LEFT_DIR, TRACK_RIGHT_DIR, LIFT_LEFT_DIR, LIFT_RIGHT_DIR, GIMBAL_YAW_DIR, GIMBAL_PITCH_DIR}
#define CHASSIS_CONTROL_TIME_MS 2u
#define GIMBAL_CONTROL_TIME 1u
#define DETECT_CONTROL_TIME 10u
#define RAD_PER_DEG 0.01745329252f
#define RPM_TO_RAD_S 0.104719755f
#define ECD_TO_RAD 0.000766990394f
#if WHEEL_BENCH
#define BENCH_MAX_RPM 300.0f
#define BENCH_ACCEL_RPM_S 600.0f
#define BENCH_TRIP_RPM 450.0f
#define BENCH_PULSE_MS 2000u
#define DRIVE_BUDGET 2400
#define WHEEL_PID {2.0f, 0.012f, 0.0f}
#define OUTPUT_LIMITS {600, 600, 600, 600, 0, 0, 0, 0, 0, 0}
#if TRACK_ENABLE || LIFT_ENABLE || GIMBAL_ENABLE || FOLLOW_ENABLE
#error Wheel bench may only drive CAN1 motors 1 to 4
#endif
#else
/* DJI standard_robot/application/chassis_task.h, speed in m/s. */
#define MAX_MOTOR_CAN_CURRENT 16000
#define M3505_MOTOR_SPEED_PID_KP 15000.0f
#define M3505_MOTOR_SPEED_PID_KI 10.0f
#define M3505_MOTOR_SPEED_PID_KD 0.0f
#define M3505_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT
#define M3505_MOTOR_SPEED_PID_MAX_IOUT 2000.0f
#define OUTPUT_LIMITS {M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_OUT, TRACK_CURRENT_MAX, TRACK_CURRENT_MAX, LIFT_CURRENT_MAX, LIFT_CURRENT_MAX, YAW_SPEED_PID_MAX_OUT, PITCH_SPEED_PID_MAX_OUT}
/* DJI standard_robot no-referee branch. Sum of four command magnitudes, not watts. */
#define NO_JUDGE_TOTAL_CURRENT_LIMIT (4 * MAX_MOTOR_CAN_CURRENT)
#define DRIVE_BUDGET NO_JUDGE_TOTAL_CURRENT_LIMIT
/* 速度误差单位 m/s，积分周期 2 ms。 */
#define WHEEL_PID {M3505_MOTOR_SPEED_PID_KP, M3505_MOTOR_SPEED_PID_KI, M3505_MOTOR_SPEED_PID_KD}
#endif
/* GM6020 转子角速度 rad/s，1 ms 速度环。按回中录波降低比例反馈，积分量按周期累加。 */
#define YAW_PID {1100.0f, 2.0f, 0.0f}
#define PITCH_PID {650.0f, 3.0f, 0.0f}
#define YAW_SPEED_PID_MAX_OUT 30000
#define PITCH_SPEED_PID_MAX_OUT 30000
#define YAW_SPEED_PID_MAX_IOUT 5000.0f
#define PITCH_SPEED_PID_MAX_IOUT 10000.0f

#if WHEEL_BENCH
#define BLOCKED_MS 250u
#endif

