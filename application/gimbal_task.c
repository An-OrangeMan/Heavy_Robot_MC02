#include "gimbal_task.h"
#include "gimbal_behaviour.h"
#include "calibrate_task.h"
void gimbal_init(gimbal_control_t *g)
{
    unsigned i;
    const fp32 gains[2][3] = {YAW_PID, PITCH_PID};
    memset(g, 0, sizeof(*g));
    for (i = 0; i < 2; i++)
        PID_init(&g->pid[i], PID_POSITION, gains[i], out_limit[YAW + i], out_limit[YAW + i] * 0.25f);
}
static void gimbal_motor_relative_angle_control(gimbal_control_t *g, const feedback_t *f, unsigned i)
{
    fp32 gain = i ? PITCH_ANGLE_KP : YAW_ANGLE_KP;
    fp32 max_rate = i ? PITCH_RATE_MAX : YAW_RATE_MAX;
    fp32 rate = limit((g->set[i] - g->angle[i]) * gain, max_rate);
    g->cmd[i] = motor_pid(&g->pid[i], YAW + i, rpm(f, YAW + i) * RPM_TO_RAD_S, rate);
    if ((g->angle[i] >= (i ? GIMBAL_PITCH_MAX_ANGLE : GIMBAL_YAW_MAX_ANGLE) * RAD_PER_DEG &&
         g->cmd[i] * direction[YAW + i] > 0) ||
        (g->angle[i] <= (i ? GIMBAL_PITCH_MIN_ANGLE : GIMBAL_YAW_MIN_ANGLE) * RAD_PER_DEG &&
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
    if (!GIMBAL_ENABLE || !active(mode))
    {
        g->last_mode = STOP;
        g->centering = 0;
        return;
    }
    gimbal_behaviour_mode_set(g, f, mode);
    for (i = 0; i < 2; i++)
        gimbal_motor_relative_angle_control(g, f, i);
}
