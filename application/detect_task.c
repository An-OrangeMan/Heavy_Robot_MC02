#include "detect_task.h"
bool_t motor_enabled(unsigned i)
{
    return i < 4 ? WHEEL_ENABLE : i < 6 ? TRACK_ENABLE : i < 8 ? LIFT_ENABLE : GIMBAL_ENABLE;
}
bool_t rc_online(const feedback_t *f)
{
#if STANDARD_CHASSIS
    return f->rc_valid && f->now - f->rc_tick <= DBUS_TIMEOUT_MS && f->now - f->rc_since >= DBUS_ONLINE_MS;
#else
    return f->rc_valid && f->now - f->rc_tick < DBUS_TIMEOUT_MS;
#endif
}
bool_t motor_online(const feedback_t *f, unsigned i)
{
    const motor_measure_t *m = &f->motor[i];
#if STANDARD_CHASSIS
    if (i < 4)
        return m->seen && f->now - m->tick <= MOTOR_TIMEOUT_MS && f->now - m->online_since >= MOTOR_ONLINE_MS;
#endif
    return m->seen && f->now - m->tick < MOTOR_TIMEOUT_MS;
}
uint32_t detect_fault(const feedback_t *f)
{
    unsigned i;
    if (f->io_fault)
        return F_IO;
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        if (motor_enabled(i) && (!motor_online(f, i) ||
            (!STANDARD_CHASSIS && f->motor[i].temperate >= MAX_MOTOR_TEMP_C)))
            return F_MOTOR;
    }
    return 0;
}
