#include "calibrate_task.h"
#include "chassis_task.h"
#include "climb_control.h"
#include "lift_control.h"
#include "gimbal_task.h"
#include "detect_task.h"
const int8_t direction[MOTOR_COUNT] = MOTOR_DIRECTIONS;
const int16_t out_limit[MOTOR_COUNT] = OUTPUT_LIMITS;
fp32 joint_angle(const feedback_t *f, unsigned motor)
{
    int zero = motor == YAW ? GIMBAL_YAW_ZERO : GIMBAL_PITCH_ZERO;
    return direction[motor] * ecd_delta(f->motor[motor].ecd, (uint16_t)zero) * ECD_TO_RAD;
}
bool_t robot_config_valid(void)
{
    unsigned i;
    static const uint8_t groups[MOTOR_COUNT] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 4};
    const fp32 gains[5][3] = {WHEEL_PID, TRACK_PID, LIFT_PID, YAW_PID, PITCH_PID};
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        if (!motor_enabled(i))
            continue;
        if ((direction[i] != 1 && direction[i] != -1) || out_limit[i] <= 0 ||
            out_limit[i] > (i < YAW ? 16384 : 30000) || gains[groups[i]][0] <= 0)
            return 0;
    }
    if ((WHEEL_ENABLE || TRACK_ENABLE || LIFT_ENABLE) && DRIVE_BUDGET <= 0)
        return 0;
    #if !STANDARD_CHASSIS
    if (!WHEEL_BENCH && WHEEL_ENABLE && (CHASSIS_WHEEL_DIAMETER <= 0 || CHASSIS_REDUCTION_RATIO <= 0 ||
                         CHASSIS_WHEEL_BASE <= 0 || CHASSIS_WHEEL_TRACK <= 0 || CHASSIS_MAX_SPEED <= 0 ||
                         CHASSIS_MAX_WZ <= 0 || CHASSIS_ACCEL <= 0 || CHASSIS_ALPHA <= 0))
        return 0;
    #endif
    if (TRACK_ENABLE && (!WHEEL_ENABLE || CLIMB_WHEEL_DIAMETER <= 0 || CLIMB_REDUCTION_RATIO <= 0 ||
                         CLIMB_SPEED_RATIO <= 0 || CLIMB_MAX_SPEED <= 0 || CLIMB_TRACK_WIDTH <= 0))
        return 0;
    if (LIFT_ENABLE && (LIFT_STICK_RPM <= 0 || LIFT_HOLD_KP <= 0))
        return 0;
    if (GIMBAL_ENABLE &&
        (GIMBAL_YAW_ZERO < 0 || GIMBAL_YAW_ZERO > 8191 || GIMBAL_PITCH_ZERO < 0 || GIMBAL_PITCH_ZERO > 8191 ||
         GIMBAL_YAW_MIN_ANGLE <= -90 || GIMBAL_YAW_MAX_ANGLE >= 90 || GIMBAL_YAW_MIN_ANGLE >= 0 ||
         GIMBAL_YAW_MAX_ANGLE <= 0 || GIMBAL_PITCH_MIN_ANGLE >= 0 || GIMBAL_PITCH_MAX_ANGLE <= 0 ||
         GIMBAL_PITCH_MIN_ANGLE <= -180 || GIMBAL_PITCH_MAX_ANGLE >= 180 || YAW_RATE_MAX <= 0 ||
         PITCH_RATE_MAX <= 0 || YAW_ANGLE_KP <= 0 || PITCH_ANGLE_KP <= 0 || GIMBAL_CENTER_RATE <= 0 ||
         PITCH_CENTER_RATE <= 0 || GIMBAL_CENTER_MIN_TIME <= 0))
        return 0;
    if (FOLLOW_ENABLE && (!GIMBAL_ENABLE || !WHEEL_ENABLE || FOLLOW_KP <= 0))
        return 0;
    return 1;
}
