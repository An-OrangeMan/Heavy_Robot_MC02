#pragma once
#include "robot_config.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "pid.h"
#include <math.h>
#include <string.h>

typedef enum
{
    STOP,
    NORMAL,
    CLIMB,
    RETRACT,
    WAIT_CENTER,
    FAULT,
    CHASSIS_NO_MOVE
} mode_t_rm;
enum
{
    F_IO = 1,
    F_MOTOR = 2,
    F_ZERO = 4,
    /* 0x08 保留给旧版串口日志。 */
    /* 0x10 保留给旧版串口日志。 */
    F_BLOCK = 32,
    F_CONFIG = 64,
    /* 0x80 保留给旧版串口日志。 */
    F_OVERSPEED = 256
};
typedef struct
{
    RC_ctrl_t rc;
    motor_measure_t motor[MOTOR_COUNT];
    motor_measure_t shoot_motor[3]; /* CAN2: left, right, trigger */
    uint32_t now, rc_tick, rc_since;
    uint8_t rc_valid, io_fault, cold_start;
    uint32_t lift_gap_count;
    fp32 gyro_z;
    uint8_t imu_ok;
} feedback_t;
typedef struct
{
    mode_t_rm mode;
    uint32_t fault, entry, stable_ticks;
    bool_t armed, zero_ok, hold, follow_active, rc_rearm;
    int32_t lift_zero[2];
    uint32_t lift_zero_gap_count;
    int32_t hold_ecd[2];
    fp32 mm[2], lift_stick_rpm;
    fp32 vx, vy, wz;
#if STANDARD_CHASSIS
    fp32 filtered_x, filtered_y;
    bool_t started, send_wheels;
#endif
#if WHEEL_BENCH
    fp32 wheel_target[4];
    uint8_t bench_selection, moving;
    uint32_t stall_ms[4];
#endif
    int16_t cmd[8];
    pid_type_def pid[8];
} chassis_move_t;
typedef struct
{
    mode_t_rm last_mode;
    bool_t centering, yaw_requested;
    uint8_t shoot_running;
    fp32 angle[2], set[2];
    fp32 center_start[2], center_duration[2], center_elapsed;
    pid_type_def pid[2];
    int16_t cmd[2];
} gimbal_control_t;
extern const int8_t direction[MOTOR_COUNT];
extern const int16_t out_limit[MOTOR_COUNT];
static inline fp32 limit(fp32 x, fp32 a)
{
    return x > a ? a : (x < -a ? -a : x);
}
static inline fp32 clip(fp32 x, fp32 a, fp32 b)
{
    return x < a ? a : (x > b ? b : x);
}
static inline fp32 approach(fp32 x, fp32 dest, fp32 dx)
{
    return x + limit(dest - x, dx);
}
static inline fp32 rpm(const feedback_t *f, unsigned i)
{
    return direction[i] * (fp32)f->motor[i].speed_rpm;
}
static inline bool_t active(mode_t_rm m)
{
    return m == NORMAL || m == CLIMB || m == RETRACT || m == WAIT_CENTER;
}
static inline int16_t motor_pid(pid_type_def *p, unsigned i, fp32 actual, fp32 target)
{
    return (int16_t)(direction[i] * limit(PID_calc(p, actual, target), out_limit[i]));
}
