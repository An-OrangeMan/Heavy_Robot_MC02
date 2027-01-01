#include "chassis_task.h"
#include "detect_task.h"
#include "chassis_power_control.h"

#if WHEEL_BENCH
/* 独立架空测试程序，不依赖车体尺寸，不允许上电自动转动。 */
static void idle(chassis_move_t *c)
{
    unsigned i;
    c->moving = 0;
    memset(c->cmd, 0, sizeof(c->cmd));
    memset(c->wheel_target, 0, sizeof(c->wheel_target));
    memset(c->stall_ms, 0, sizeof(c->stall_ms));
    for (i = 0; i < 4; i++)
        PID_clear(&c->pid[i]);
}
static void stop(chassis_move_t *c)
{
    idle(c);
    c->armed = 0;
    c->stable_ticks = 0;
    c->mode = c->fault ? FAULT : STOP;
}
static fp32 stick(int16_t v)
{
    if (v >= -60 && v <= 60)
        return 0;
    return limit((v + (v > 0 ? -60 : 60)) / 600.0f, 1.0f);
}
void chassis_step(chassis_move_t *c, const feedback_t *f)
{
    uint8_t sw = f->rc.rc.s[0], sel = f->rc.rc.s[1];
    uint32_t fault = detect_fault(f);
    fp32 axis[4], w[4] = {0}, peak = 1.0f;
    unsigned i, nonzero = 0;
    for (i = 0; i < 4; i++)
    {
        axis[i] = stick(f->rc.rc.ch[i]);
        if (axis[i] != 0)
            nonzero++;
        if (fabsf(rpm(f, i)) > BENCH_TRIP_RPM)
            fault |= F_OVERSPEED;
    }
    if (c->armed && fault)
        c->fault |= fault;
    if (c->fault || fault || !rc_online(f) || sw == RC_SW_UP || sel == RC_SW_UP)
    {
        stop(c);
        return;
    }
    if (sw == RC_SW_DOWN)
    {
        idle(c);
        c->mode = STOP;
        if (nonzero || sel != c->bench_selection)
            c->stable_ticks = 0;
        c->bench_selection = sel;
        if (!nonzero && c->stable_ticks < 125)
            c->stable_ticks++;
        c->armed = c->stable_ticks == 125;
        return;
    }
    if (sw != RC_SW_MID || !c->armed || sel != c->bench_selection || (c->mode == STOP && nonzero))
    {
        stop(c);
        return;
    }
    c->mode = NORMAL;
    if (!nonzero)
    {
        idle(c);
        return;
    }
    if (sel == RC_SW_DOWN)
    {
        /* 单轮：右竖、右横、左竖、左横分别控制 1、2、3、4。 */
        if (nonzero != 1)
        {
            stop(c);
            return;
        }
        w[0] = axis[1];
        w[1] = axis[0];
        w[2] = axis[3];
        w[3] = axis[2];
    }
    else
    {
        if (axis[3] != 0)
        {
            stop(c);
            return;
        }
        mix_wheels(axis[1], -axis[0], -axis[2], w);
    }
    if (!c->moving)
    {
        c->entry = f->now;
        c->moving = 1;
    }
    if (f->now - c->entry >= BENCH_PULSE_MS)
    {
        stop(c);
        return;
    }
    for (i = 0; i < 4; i++)
        if (fabsf(w[i]) > peak)
            peak = fabsf(w[i]);
    for (i = 0; i < 4; i++)
    {
        fp32 goal = BENCH_MAX_RPM * w[i] / peak;
        fp32 actual = rpm(f, i);
        if (goal == 0)
        {
            c->cmd[i] = 0;
            c->wheel_target[i] = 0;
            c->stall_ms[i] = 0;
            PID_clear(&c->pid[i]);
            continue;
        }
        c->wheel_target[i] = approach(c->wheel_target[i], goal, BENCH_ACCEL_RPM_S * 0.002f);
        c->cmd[i] = motor_pid(&c->pid[i], i, actual, c->wheel_target[i]);
        if (fabsf(c->wheel_target[i]) > 100 && fabsf(actual) < 10)
            c->stall_ms[i] += CHASSIS_CONTROL_TIME_MS;
        else
            c->stall_ms[i] = 0;
        if (c->stall_ms[i] >= BLOCKED_MS)
        {
            c->fault |= F_BLOCK;
            stop(c);
            return;
        }
    }
    chassis_power_control(c);
}
#endif
