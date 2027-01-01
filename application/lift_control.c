#include "lift_control.h"
#include "detect_task.h"

static void lift_reset(chassis_move_t *c)
{
    c->hold = 0;
    c->lift_stick_rpm = 0;
    PID_clear(&c->pid[LIFT_L]);
    PID_clear(&c->pid[LIFT_R]);
}

/* 编码器累计值按 32 位回绕。机械参数仅用于串口显示。 */
static fp32 rotor_turns(const feedback_t *f, unsigned j, int32_t origin)
{
    int32_t delta = (int32_t)((uint32_t)f->motor[j].total_ecd - (uint32_t)origin);
    return direction[j] * (fp32)delta / 8192.0f;
}
void lift_feedback(chassis_move_t *c, const feedback_t *f)
{
    unsigned i;
    const fp32 ratio = LIFT_REDUCTION_RATIO;
    if (!LIFT_ENABLE)
        return;
    if (!motor_online(f, LIFT_L) || !motor_online(f, LIFT_R) ||
        (c->zero_ok && f->lift_gap_count != c->lift_zero_gap_count))
    {
        c->zero_ok = 0;
        lift_reset(c);
        return;
    }
    for (i = 0; i < 2; ++i)
    {
        unsigned j = LIFT_L + i;
        if (!c->zero_ok)
            c->lift_zero[i] = f->motor[j].total_ecd;
        c->mm[i] = ratio > 0 ? rotor_turns(f, j, c->lift_zero[i]) *
                   3.14159265f * LIFT_PITCH_DIAMETER / ratio : 0;
    }
    c->lift_zero_gap_count = f->lift_gap_count;
    c->zero_ok = 1;
}

void lift_control(chassis_move_t *c, const feedback_t *f)
{
    unsigned i;
    fp32 manual;
    if (!LIFT_ENABLE || !c->zero_ok || !rc_online(f) || c->fault)
    {
        lift_reset(c);
        return;
    }
    manual = c->mode == CLIMB ? rc_axis(f->rc.rc.ch[RC_RIGHT_Y]) * LIFT_STICK_RPM : 0;
    for (i = 0; i < 2; ++i)
    {
        unsigned j = LIFT_L + i;
        fp32 target = manual;
        if (manual == 0)
        {
            /* 松杆或退出越阶时捕获本侧位置，不向启动零位移动。 */
            if (!c->hold)
                c->hold_ecd[i] = f->motor[j].total_ecd;
            target = limit(-rotor_turns(f, j, c->hold_ecd[i]) * 60.0f * LIFT_HOLD_KP,
                           LIFT_STICK_RPM);
        }
        else if (manual * c->lift_stick_rpm <= 0 && manual * c->pid[j].Iout < 0)
            c->pid[j].Iout = 0;
        c->cmd[j] = motor_pid(&c->pid[j], j, rpm(f, j), target);
    }
    c->hold = manual == 0;
    c->lift_stick_rpm = manual;
}
