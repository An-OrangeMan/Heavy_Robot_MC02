#pragma once
#include "robot.h"
/* 软件限制，度。编码器零位 -1 表示尚未标定。 */
#define GIMBAL_YAW_ZERO 7994 /* 正对车头 */
#define GIMBAL_PITCH_ZERO 5868 /* 炮管水平 */
#define GIMBAL_YAW_MAX_ANGLE 84.27f
#define GIMBAL_YAW_MIN_ANGLE (-84.27f)
/* 本机实测区间不跨 8191/0，抬高时编码器递增。 */
#define GIMBAL_PITCH_TOP_ECD 6388
#define GIMBAL_PITCH_BOTTOM_ECD 5861
#define GIMBAL_PITCH_MAX_ANGLE ((GIMBAL_PITCH_TOP_ECD - GIMBAL_PITCH_ZERO) * (360.0f / 8192.0f))
#define GIMBAL_PITCH_MIN_ANGLE ((GIMBAL_PITCH_BOTTOM_ECD - GIMBAL_PITCH_ZERO) * (360.0f / 8192.0f))
#define PITCH_BOTTOM_BLEND_ECD 23.0f /* 下限前约 1.01°，仅渐减向下输出 */
#define YAW_ANGLE_KP 10.0f
#define PITCH_ANGLE_KP 15.0f
/* Pitch 水平时的补偿指令，单位为 GM6020 原始控制值。正值沿俯仰正方向，0 关闭。 */
#define PITCH_GRAVITY_K 0.0f
/* 编码器标定零位对应的实际仰角，单位为度。 */
#define PITCH_ZERO_ELEVATION_DEG 0.0f
#define YAW_RATE_MAX (120.0f * RAD_PER_DEG)
#define PITCH_RATE_MAX (45.0f * RAD_PER_DEG)
#define GIMBAL_CENTER_RATE (30.0f * RAD_PER_DEG)
#define PITCH_CENTER_RATE (15.0f * RAD_PER_DEG)
#define GIMBAL_CENTER_MIN_TIME 0.65f /* s */
#define GIMBAL_DT (GIMBAL_CONTROL_TIME * 0.001f)
/* 仅在低速且积分阻碍纠偏时释放，Pitch 小误差保留承载积分。 */
#define YAW_UNWIND_ANGLE (0.20f * RAD_PER_DEG)
#define PITCH_UNWIND_ANGLE (3.0f * RAD_PER_DEG)
#define GIMBAL_UNWIND_TAU 0.25f /* s */
bool_t gimbal_feedback_ready(const feedback_t *f);
void gimbal_init(gimbal_control_t *g);
void gimbal_step(gimbal_control_t *g, const feedback_t *f, mode_t_rm mode);
void gimbal_task(void const *arg);
