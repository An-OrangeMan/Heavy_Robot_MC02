#include "gimbal_task.h"
#include "gimbal_behaviour.h"
#include "calibrate_task.h"
#include "detect_task.h"

bool_t gimbal_feedback_ready(const feedback_t *f)
{
    return GIMBAL_ENABLE && motor_online(f, YAW) && motor_online(f, PITCH);
}

void gimbal_init(gimbal_control_t *g)
{
    unsigned i;
    const fp32 gains[2][3] = {YAW_PID, PITCH_PID};
    memset(g, 0, sizeof(*g));
    for (i = 0; i < 2; i++)
        PID_init(&g->pid[i], PID_POSITION, gains[i], out_limit[YAW + i],
                 i ? PITCH_SPEED_PID_MAX_IOUT : YAW_SPEED_PID_MAX_IOUT);
}
static void gimbal_motor_relative_angle_control(gimbal_control_t *g, const feedback_t *f, unsigned i)
{
    fp32 gain = i ? PITCH_ANGLE_KP : YAW_ANGLE_KP;
    fp32 max_rate = i ? PITCH_RATE_MAX : YAW_RATE_MAX;
    fp32 error = g->set[i] - g->angle[i];
    fp32 rate = limit(error * gain, max_rate);
    fp32 actual = rpm(f, YAW + i) * RPM_TO_RAD_S;
    fp32 threshold = i ? PITCH_UNWIND_ANGLE : YAW_UNWIND_ANGLE;
    fp32 output, previous_i;
    /* 实际转速已经超过目标时保留制动力。只衰减与位置、速度误差均反向的旧积分。 */
    if (fabsf(error) > threshold && error * g->pid[i].Iout < 0.0f &&
        (rate - actual) * g->pid[i].Iout < 0.0f && fabsf(actual) < max_rate)
        g->pid[i].Iout *= GIMBAL_UNWIND_TAU / (GIMBAL_UNWIND_TAU + GIMBAL_DT);
    previous_i = g->pid[i].Iout;
    output = PID_calc(&g->pid[i], actual, rate);
    if (YAW + i == PITCH && PITCH_GRAVITY_K != 0.0f)
        output += PITCH_GRAVITY_K * cosf(g->angle[i] + PITCH_ZERO_ELEVATION_DEG * RAD_PER_DEG);
    if (YAW + i == PITCH)
    {
        /* 使用原始计数判断端点，避免角度换算舍入。上抬和向上制动不衰减。 */
        fp32 gap = (fp32)ecd_delta(f->motor[PITCH].ecd, GIMBAL_PITCH_BOTTOM_ECD);
        if (gap < PITCH_BOTTOM_BLEND_ECD && output < 0.0f)
        {
            fp32 scale = clip(gap / PITCH_BOTTOM_BLEND_ECD, 0.0f, 1.0f);
            /* 取消本周期向下累积，保留反向消积分。触底时逐步卸掉残余负积分。 */
            if (g->pid[i].Iout < previous_i)
            {
                output += previous_i - g->pid[i].Iout;
                g->pid[i].Iout = previous_i;
            }
            if (gap <= 0.0f && g->pid[i].Iout < 0.0f)
                g->pid[i].Iout *= GIMBAL_UNWIND_TAU / (GIMBAL_UNWIND_TAU + GIMBAL_DT);
            if (output < 0.0f)
                output *= scale;
        }
    }
    g->cmd[i] = (int16_t)(direction[YAW + i] * limit(output, out_limit[YAW + i]));
    if ((g->angle[i] >= (i ? GIMBAL_PITCH_MAX_ANGLE : GIMBAL_YAW_MAX_ANGLE) * RAD_PER_DEG &&
         g->cmd[i] * direction[YAW + i] > 0) ||
        (i == 0 && g->angle[i] <= GIMBAL_YAW_MIN_ANGLE * RAD_PER_DEG &&
         g->cmd[i] * direction[YAW + i] < 0))
    {
        g->cmd[i] = 0;
        PID_clear(&g->pid[i]);
    }
}
void gimbal_step(gimbal_control_t *g, const feedback_t *f, mode_t_rm mode)
{
    unsigned i;
    for (i = 0; i < 2; i++)
    {
        g->angle[i] = joint_angle(f, YAW + i);
        g->cmd[i] = 0;
    }
    if (!gimbal_feedback_ready(f) || (mode != NORMAL && mode != CLIMB))
    {
        for (i = 0; i < 2; i++)
        {
            g->set[i] = g->angle[i];
            PID_clear(&g->pid[i]);
        }
        g->last_mode = STOP;
        g->centering = 0;
        g->yaw_requested = 0;
        return;
    }
    gimbal_behaviour_mode_set(g, f, mode);
    for (i = 0; i < 2; i++)
        gimbal_motor_relative_angle_control(g, f, i);
}
