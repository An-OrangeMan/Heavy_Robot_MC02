#pragma once
#include "robot.h"
/* mm，减速比 = 电机转数 / 轮轴转数。零表示未标定。 */
#define CHASSIS_WHEEL_DIAMETER 150.0f
#define CHASSIS_WHEEL_BASE 380.0f
#define CHASSIS_WHEEL_TRACK 465.0f
#define CHASSIS_REDUCTION_RATIO 19.0f
#if STANDARD_CHASSIS
#define CHASSIS_RC_DEADLINE 10
#define CHASSIS_VX_RC_SEN 0.006f
#define CHASSIS_VY_RC_SEN 0.006f
#define CHASSIS_WZ_RC_SEN 0.01f
#define CHASSIS_ACCEL_X_NUM 0.1666666667f
#define CHASSIS_ACCEL_Y_NUM 0.3333333333f
#define NORMAL_MAX_CHASSIS_SPEED_X 3.79f
#define NORMAL_MAX_CHASSIS_SPEED_Y 3.79f
#define MAX_WHEEL_SPEED 4.0f
#define CHASSIS_MAX_SPEED MAX_WHEEL_SPEED
#else
#define CHASSIS_MAX_SPEED 3.78f /* m/s, 150 mm wheel, 482 output rpm at 24 V no load */
#define CHASSIS_MAX_WZ 3.0f    /* rad/s */
#define CHASSIS_ACCEL 3.0f     /* m/s² */
#define CHASSIS_ALPHA 6.0f     /* rad/s² */
#endif
#define FOLLOW_WZ_MAX 3.0f /* rad/s */
#define FOLLOW_KP 3.0f /* 1/s，待实车整定 */
#define FOLLOW_DEADBAND (1.0f * RAD_PER_DEG)
#define M3508_MOTOR_RPM_TO_VECTOR rpm_factor(CHASSIS_WHEEL_DIAMETER, CHASSIS_REDUCTION_RATIO)
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR
static inline fp32 rpm_factor(fp32 d, fp32 ratio)
{
    return ratio > 0 ? 3.14159265f * d / (60000.0f * ratio) : 0;
}
void mix_wheels(fp32 vx, fp32 vy, fp32 r, fp32 w[4]);
void chassis_init(chassis_move_t *c);
void chassis_step(chassis_move_t *c, const feedback_t *f);
void chassis_vector_to_mecanum_wheel_speed(fp32 vx, fp32 vy, fp32 wz, fp32 out[4]);
void chassis_task(void const *arg);
