#include "gimbal_behaviour.h"
#include "gimbal_task.h"
#include "chassis_task.h"
void gimbal_behaviour_mode_set(gimbal_control_t *g, const feedback_t *f, mode_t_rm mode)
{
    unsigned i;
    if (mode != g->last_mode)
    {
        g->yaw_requested = 0;
        for (i = 0; i < 2; i++)
        {
            g->set[i] = g->angle[i];
            PID_clear(&g->pid[i]);
        }
    }
    /* 仅从停止状态首次进入正常模式时缓慢回中。越阶退出保留当前相对姿态。 */
    if (mode != NORMAL)
        g->centering = 0;
    if (mode == NORMAL && g->last_mode == STOP)
        g->centering = 1;
    if (mode == NORMAL && (rc_axis(f->rc.rc.ch[RC_RIGHT_X]) != 0 || rc_axis(f->rc.rc.ch[RC_RIGHT_Y]) != 0))
        g->centering = 0;
    if (g->centering)
    {
        for (i = 0; i < 2; i++)
            g->set[i] = approach(g->set[i], 0, GIMBAL_CENTER_RATE * 0.001f);
        if (g->set[0] == 0 && g->set[1] == 0)
            g->centering = 0;
    }
    else if (mode == NORMAL)
    {
        fp32 yaw = -rc_axis(f->rc.rc.ch[RC_RIGHT_X]) * YAW_RATE_MAX;
        if (yaw != 0)
            g->yaw_requested = 1;
        /* 相对目标随跟随增益衰减，避免松杆后保持偏角导致底盘持续转动。 */
        if (FOLLOW_ENABLE && g->yaw_requested)
        {
            fp32 rate = limit(yaw - FOLLOW_KP * g->set[0], YAW_RATE_MAX);
            g->set[0] += rate * 0.001f;
            if (yaw == 0 && fabsf(g->set[0]) < ECD_TO_RAD)
                g->set[0] = 0;
        }
        else
            g->set[0] += yaw * 0.001f;
        g->set[1] += rc_axis(f->rc.rc.ch[RC_RIGHT_Y]) * PITCH_RATE_MAX * 0.001f;
    }
    g->set[0] = clip(g->set[0], GIMBAL_YAW_MIN_ANGLE * RAD_PER_DEG, GIMBAL_YAW_MAX_ANGLE * RAD_PER_DEG);
    g->set[1] = clip(g->set[1], GIMBAL_PITCH_MIN_ANGLE * RAD_PER_DEG, GIMBAL_PITCH_MAX_ANGLE * RAD_PER_DEG);
    g->last_mode = mode;
}
