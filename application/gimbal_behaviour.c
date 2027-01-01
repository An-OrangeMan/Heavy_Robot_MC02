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
            /* 越阶切换时保留速度环积分，避免 Pitch 瞬间失去保持力。 */
            if (g->last_mode == STOP)
                PID_clear(&g->pid[i]);
        }
    }
    /* 仅从停止状态首次进入正常模式时缓慢回中。越阶退出保留当前相对姿态。 */
    if (mode != NORMAL)
        g->centering = 0;
    if (mode == NORMAL && g->last_mode == STOP)
    {
        g->centering = 1;
        g->center_elapsed = 0;
        for (i = 0; i < 2; ++i)
        {
            fp32 peak = i ? PITCH_CENTER_RATE : GIMBAL_CENTER_RATE;
            /* 三次插值的峰值速度为平均速度的 1.5 倍。 */
            fp32 duration = 1.5f * fabsf(g->angle[i]) / peak;
            g->center_start[i] = g->angle[i];
            g->center_duration[i] = duration < GIMBAL_CENTER_MIN_TIME ? GIMBAL_CENTER_MIN_TIME : duration;
        }
    }
    if (mode == NORMAL && (rc_axis(f->rc.rc.ch[RC_RIGHT_X]) != 0 || rc_axis(f->rc.rc.ch[RC_RIGHT_Y]) != 0))
        g->centering = 0;
    if (g->centering)
    {
        g->center_elapsed += GIMBAL_DT;
        g->centering = 0;
        for (i = 0; i < 2; i++)
        {
            fp32 t = g->center_elapsed / g->center_duration[i];
            if (t >= 1.0f)
                g->set[i] = 0;
            else
            {
                g->set[i] = g->center_start[i] * (1.0f - t) * (1.0f - t) * (1.0f + 2.0f * t);
                g->centering = 1;
            }
        }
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
            g->set[0] += rate * GIMBAL_DT;
            if (yaw == 0 && fabsf(g->set[0]) < ECD_TO_RAD)
                g->set[0] = 0;
        }
        else
            g->set[0] += yaw * GIMBAL_DT;
        g->set[1] += rc_axis(f->rc.rc.ch[RC_RIGHT_Y]) * PITCH_RATE_MAX * GIMBAL_DT;
    }
    g->set[0] = clip(g->set[0], GIMBAL_YAW_MIN_ANGLE * RAD_PER_DEG, GIMBAL_YAW_MAX_ANGLE * RAD_PER_DEG);
    g->set[1] = clip(g->set[1], GIMBAL_PITCH_MIN_ANGLE * RAD_PER_DEG, GIMBAL_PITCH_MAX_ANGLE * RAD_PER_DEG);
    g->last_mode = mode;
}
