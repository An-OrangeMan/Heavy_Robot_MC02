#include "climb_control.h"
#include "chassis_task.h"
void climb_control(chassis_move_t *c, const feedback_t *f)
{
    unsigned i;
    fp32 k = rpm_factor(CLIMB_WHEEL_DIAMETER, CLIMB_REDUCTION_RATIO);
    for (i = TRACK_L; i <= TRACK_R; i++)
    {
        if (!TRACK_ENABLE || c->mode != CLIMB)
        {
            PID_clear(&c->pid[i]);
            c->cmd[i] = 0;
        }
        else
        {
            fp32 local = c->vx + (i == TRACK_L ? -1 : 1) * c->wz * CLIMB_TRACK_WIDTH * 0.0005f;
            c->cmd[i] =
                motor_pid(&c->pid[i], i, k * rpm(f, i), limit(local * CLIMB_SPEED_RATIO, CLIMB_MAX_SPEED));
        }
    }
}
