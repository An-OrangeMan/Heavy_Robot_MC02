#pragma once
#include "robot.h"

/* new_robot/Application/shoot.h: CH4 up negative, down positive. */
#define SHOOT_WHEEL_SIGN                 1
#define SHOOT_MODE_CHANNEL               4

#define SHOOT_CONTROL_TIME               2u

#define SHOOT_WHEEL_FRIC_ON              (-400)
#define SHOOT_WHEEL_CENTER               10
#define SHOOT_WHEEL_SINGLE_MIN           200
#define SHOOT_WHEEL_SINGLE_MAX           450
#define SHOOT_WHEEL_CONTINUOUS_MIN       450

#define SHOOT_FRIC_INSURANCE_TIME        100
#define SHOOT_FRIC_INSURANCE_CYCLES      (SHOOT_FRIC_INSURANCE_TIME / SHOOT_CONTROL_TIME)

/* 摩擦轮目标转速与加速参数 */
#define SHOOT_FRIC_LEFT_SPEED            7000.0f
#define SHOOT_FRIC_RIGHT_SPEED           (-7000.0f)
#define SHOOT_FRIC_ADD_SPEED             15000.0f

/* 仅在退出运行时短时制动，电流为 CAN 指令值。 */
#define SHOOT_FRIC_BRAKE_CURRENT         3000.0f
#define SHOOT_FRIC_STOP_RPM              80
#define SHOOT_FRIC_BRAKE_MS              800U
#define SHOOT_FRIC_FEEDBACK_MS           20U

/* 摩擦轮速度环 */
#define SHOOT_FRIC_SPEED_PID_KP          15.0f
#define SHOOT_FRIC_SPEED_PID_KI          0.0f
#define SHOOT_FRIC_SPEED_PID_KD          0.0f
#define SHOOT_FRIC_SPEED_PID_MAX_OUT     10000.0f
#define SHOOT_FRIC_SPEED_PID_MAX_IOUT    1000.0f

/* 拨弹减速比、方向与目标转速 */
#define SHOOT_TRIGGER_GEAR_RATIO         (268.0f / 17.0f)
#define SHOOT_PI                         3.14159265358979f
#define SHOOT_MOTOR_RPM_TO_SPEED         (2.0f * SHOOT_PI / (60.0f *  SHOOT_TRIGGER_GEAR_RATIO))
#define SHOOT_TRIGGER_DIR                1.0f

#define SHOOT_TRIGGER_SLOTS              12.0f
#define SHOOT_TRIGGER_FREQ_HZ            15.0f
#define SHOOT_TRIGGER_SPEED              (2.0f * SHOOT_PI * SHOOT_TRIGGER_FREQ_HZ / SHOOT_TRIGGER_SLOTS)
#define SHOOT_CONTINUE_TRIGGER_SPEED     SHOOT_TRIGGER_SPEED

/* 拨弹速度环 */
#define SHOOT_TRIGGER_SPEED_PID_KP       1300.0f
#define SHOOT_TRIGGER_SPEED_PID_KI       1.0f
#define SHOOT_TRIGGER_SPEED_PID_KD       0.0f
#define SHOOT_TRIGGER_SPEED_PID_MAX_OUT  16000.0f
#define SHOOT_TRIGGER_SPEED_PID_MAX_IOUT 9000.0f

#define SHOOT_MOTOR_TIMEOUT_MS           100

typedef enum
{
    SHOOT_POWER_OFF = 0,
    SHOOT_STOP,        
    SHOOT_RUN,          
} shoot_mode_e;

typedef struct
{
    shoot_mode_e shoot_mode;
    pid_type_def fric_pid[2], trigger_motor_pid;
    fp32 ramp[2], speed, last_speed, trigger_speed_cmd;
    int16_t wheel, cmd[4];
    bool_t fric_switch_armed, braking[2], online[3];
    uint16_t fric_toggle_time;
    uint32_t fric_stop_tick;
} shoot_control_t;

extern shoot_control_t shoot_control;
void shoot_init(void);
void shoot_control_loop(const feedback_t *f);
const shoot_control_t *get_shoot_control_point(void);
