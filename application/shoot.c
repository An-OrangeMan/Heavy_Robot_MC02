#include "shoot.h"
#include "detect_task.h"

shoot_control_t shoot_control;
static const fp32 fric_target[2] = {SHOOT_FRIC_LEFT_SPEED, SHOOT_FRIC_RIGHT_SPEED};

void shoot_init(void)
{
    unsigned i;
    const fp32 fric[3] = {SHOOT_FRIC_SPEED_PID_KP, SHOOT_FRIC_SPEED_PID_KI, SHOOT_FRIC_SPEED_PID_KD};
    const fp32 trigger[3] = {SHOOT_TRIGGER_SPEED_PID_KP, SHOOT_TRIGGER_SPEED_PID_KI, SHOOT_TRIGGER_SPEED_PID_KD};
    memset(&shoot_control, 0, sizeof(shoot_control));
    for (i = 0; i < 2; ++i)
        PID_init(&shoot_control.fric_pid[i], PID_POSITION, fric,
                 SHOOT_FRIC_SPEED_PID_MAX_OUT, SHOOT_FRIC_SPEED_PID_MAX_IOUT);
    PID_init(&shoot_control.trigger_motor_pid, PID_POSITION, trigger,
             SHOOT_TRIGGER_SPEED_PID_MAX_OUT, SHOOT_TRIGGER_SPEED_PID_MAX_IOUT);
}

static void shoot_feedback_update(shoot_control_t *s, const feedback_t *f)
{
    unsigned i;
    fp32 old = s->speed;
    s->wheel = f->rc.rc.ch[SHOOT_MODE_CHANNEL] * SHOOT_WHEEL_SIGN;
    for (i = 0; i < 3; ++i)
    {
        const motor_measure_t *m = &f->shoot_motor[i];
        s->online[i] = m->seen && f->now - m->tick <
            (i == 2 ? SHOOT_MOTOR_TIMEOUT_MS : SHOOT_FRIC_FEEDBACK_MS);
    }
    s->speed = 1.72570986f * old - 0.75594777f * s->last_speed +
               0.03023791f * f->shoot_motor[2].speed_rpm * SHOOT_MOTOR_RPM_TO_SPEED;
    s->last_speed = old;
}

static void shoot_set_mode(shoot_control_t *s, const feedback_t *f)
{
    bool_t off = !rc_online(f) || f->rc.rc.s[0] == RC_SW_DOWN;
    if (off || !s->online[0] || !s->online[1] ||
        (s->shoot_mode != SHOOT_RUN && (s->braking[0] || s->braking[1] ||
         fabsf((fp32)f->shoot_motor[0].speed_rpm) > SHOOT_FRIC_STOP_RPM ||
         fabsf((fp32)f->shoot_motor[1].speed_rpm) > SHOOT_FRIC_STOP_RPM)))
    {
        s->shoot_mode = off ? SHOOT_POWER_OFF : SHOOT_STOP;
        s->fric_switch_armed = 0;
        s->fric_toggle_time = 0;
        return;
    }
    if (s->shoot_mode == SHOOT_POWER_OFF)
        s->shoot_mode = SHOOT_STOP;
    if (s->wheel > -SHOOT_WHEEL_CENTER && s->wheel < SHOOT_WHEEL_CENTER)
        s->fric_switch_armed = 1;
    if (!s->fric_switch_armed || s->wheel > SHOOT_WHEEL_FRIC_ON)
    {
        s->fric_toggle_time = 0;
        return;
    }
    /* new_robot: hold up to start, next up stops immediately. */
    if (s->shoot_mode == SHOOT_STOP && ++s->fric_toggle_time < SHOOT_FRIC_INSURANCE_CYCLES)
        return;
    s->shoot_mode = s->shoot_mode == SHOOT_RUN ? SHOOT_STOP : SHOOT_RUN;
    s->fric_switch_armed = 0;
    s->fric_toggle_time = 0;
}

static void fric_stop(shoot_control_t *s, const feedback_t *f, bool_t was_running)
{
    unsigned i;
    if (was_running)
        s->fric_stop_tick = f->now;
    for (i = 0; i < 2; ++i)
    {
        fp32 rpm_now = f->shoot_motor[i].speed_rpm;
        fp32 sign = fric_target[i] < 0 ? -1.0f : 1.0f;
        PID_clear(&s->fric_pid[i]);
        s->ramp[i] = 0;
        s->braking[i] = (was_running || s->braking[i]) && rc_online(f) && s->online[i] &&
                        sign * rpm_now > SHOOT_FRIC_STOP_RPM &&
                        f->now - s->fric_stop_tick < SHOOT_FRIC_BRAKE_MS;
        if (s->braking[i])
            s->cmd[i] = (int16_t)limit(-SHOOT_FRIC_SPEED_PID_KP * rpm_now, SHOOT_FRIC_BRAKE_CURRENT);
    }
}

void shoot_control_loop(const feedback_t *f)
{
    unsigned i;
    shoot_control_t *s = &shoot_control;
    bool_t was_running = s->shoot_mode == SHOOT_RUN;
    shoot_feedback_update(s, f);
    shoot_set_mode(s, f);
    memset(s->cmd, 0, sizeof(s->cmd));
    s->trigger_speed_cmd = 0;
    if (s->shoot_mode != SHOOT_RUN)
    {
        PID_clear(&s->trigger_motor_pid);
        fric_stop(s, f, was_running);
        return;
    }
    for (i = 0; i < 2; ++i)
    {
        s->ramp[i] = approach(s->ramp[i], fric_target[i], SHOOT_FRIC_ADD_SPEED * SHOOT_CONTROL_TIME * 0.001f);
        s->cmd[i] = (int16_t)PID_calc(&s->fric_pid[i], f->shoot_motor[i].speed_rpm, s->ramp[i]);
    }
    if (s->wheel > SHOOT_WHEEL_CONTINUOUS_MIN)
        s->trigger_speed_cmd = SHOOT_CONTINUE_TRIGGER_SPEED;
    else if (s->wheel > SHOOT_WHEEL_SINGLE_MIN && s->wheel <= SHOOT_WHEEL_SINGLE_MAX)
        s->trigger_speed_cmd = SHOOT_TRIGGER_SPEED;
    if (s->online[2] && s->trigger_speed_cmd > 0)
    {
        fp32 out = PID_calc(&s->trigger_motor_pid, s->speed * SHOOT_TRIGGER_DIR, s->trigger_speed_cmd);
        if (out > 0)
            s->cmd[2] = (int16_t)(out * SHOOT_TRIGGER_DIR);
    }
    else
        PID_clear(&s->trigger_motor_pid);
}

const shoot_control_t *get_shoot_control_point(void)
{
    return &shoot_control;
}
