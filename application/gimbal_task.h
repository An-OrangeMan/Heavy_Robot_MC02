#pragma once
#include "robot.h"
/* 软件限制，度。编码器零位 -1 表示尚未标定。 */
#define GIMBAL_YAW_ZERO (-1)
#define GIMBAL_PITCH_ZERO (-1)
#define GIMBAL_YAW_MAX_ANGLE 84.27f
#define GIMBAL_YAW_MIN_ANGLE (-84.27f)
#define GIMBAL_PITCH_MAX_ANGLE 0.0f
#define GIMBAL_PITCH_MIN_ANGLE 0.0f
#define YAW_ANGLE_KP 0.0f
#define PITCH_ANGLE_KP 0.0f
#define YAW_RATE_MAX 0.0f /* rad/s */
#define PITCH_RATE_MAX 0.0f
#define GIMBAL_CENTER_RATE 0.0f
void gimbal_init(gimbal_control_t *g);
void gimbal_step(gimbal_control_t *g, const feedback_t *f, mode_t_rm mode);
void gimbal_task(void const *arg);
