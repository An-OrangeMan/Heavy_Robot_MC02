#include "chassis_behaviour.h"
#include "lift_control.h"
#include "detect_task.h"
#include "calibrate_task.h"
#include "gimbal_task.h"
bool_t sticks_centered(const feedback_t *f)
{
    unsigned i;
    for (i = 0; i < 4; i++)
        if (rc_axis(f->rc.rc.ch[i]) != 0)
            return 0;
    return 1;
}
void chassis_behaviour_mode_set(chassis_move_t *c, const feedback_t *f)
{
    uint8_t sw = f->rc.rc.s[0];
#if STANDARD_CHASSIS
    unsigned i, online = 0;
    bool_t remote = rc_online(f);
    for (i = 0; i < 4; ++i)
        online += motor_online(f, i);
    if (remote && online == 4)
        c->started = 1;
    c->send_wheels = c->started && online != 0;
    lift_feedback(c, f);
    c->armed = remote && (c->send_wheels || (LIFT_ENABLE && c->zero_ok) || gimbal_feedback_ready(f));
    if (!c->armed)
        c->mode = STOP;
    else if (sw == RC_SW_DOWN)
        c->mode = CHASSIS_NO_MOVE;
    else
        c->mode = sw == RC_SW_UP ? CLIMB : NORMAL;
#else
    uint32_t fault = detect_fault(f);
    if (fault && (c->armed || c->zero_ok))
        c->fault |= fault;
    if (c->fault)
    {
        c->mode = FAULT;
        c->armed = 0;
        return;
    }
    if (fault || !rc_online(f))
    {
        if (c->armed && !rc_online(f))
            c->rc_rearm = 1;
        c->mode = STOP;
        c->armed = 0;
        return;
    }
    lift_feedback(c, f);
    if (c->fault)
    {
        c->mode = FAULT;
        c->armed = 0;
        return;
    }
    if (sw == RC_SW_DOWN)
    {
        c->mode = STOP;
        c->armed = sticks_centered(f) && (!LIFT_ENABLE || c->zero_ok);
        if (c->armed)
            c->rc_rearm = 0;
        return;
    }
    if (!c->armed)
    {
        c->mode = STOP;
        return;
    }
    if (sw == RC_SW_UP)
    {
        /* 上档按当前杆量立即切换。 */
        c->mode = CLIMB;
        return;
    }
    c->mode = NORMAL;
#endif
}
