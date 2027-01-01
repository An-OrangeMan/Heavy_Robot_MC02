#pragma once
#include "robot.h"
void robot_io_init(void);
void robot_snapshot(feedback_t *f);
void CAN_cmd_chassis(const int16_t cmd[8]);
void CAN_cmd_gimbal(const int16_t cmd[2]);
void CAN_cmd_shoot(const int16_t cmd[4]);
typedef struct
{
    uint32_t can_rx[2], can_tx[2], bad_frames, tx_errors, rx_lost, dbus_frames, dbus_errors;
    uint32_t gap_ms[MOTOR_COUNT], max_period[2], fault;
    uint16_t online_mask;
    uint8_t mode, armed, zero_ok, imu_ok;
    fp32 height[2], angle[2];
    uint16_t stack_free[4];
    int16_t channels[4], rpm[MOTOR_COUNT], current[MOTOR_COUNT];
    uint16_t ecd[MOTOR_COUNT];
    uint8_t switches[2];
} robot_debug_t;
extern volatile robot_debug_t robot_debug;
