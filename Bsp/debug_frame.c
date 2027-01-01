#include "debug_uart.h"
#include "shoot.h"
#include "detect_task.h"

uint16_t debug_crc(const debug_frame_t *p)
{
    const uint8_t *raw = (const uint8_t *)p;
    uint16_t crc = 0xffff;
    unsigned i, b;
    for (i = 0; i < offsetof(debug_frame_t, crc); i++)
    {
        crc ^= (uint16_t)raw[i] << 8;
        for (b = 0; b < 8; b++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

void debug_frame_fill(debug_frame_t *p, const feedback_t *f, const chassis_move_t *c,
                      const gimbal_control_t *g, const volatile robot_debug_t *d, uint32_t seq,
                      uint32_t dropped)
{
    unsigned i;
    memcpy(p->magic, DEBUG_MAGIC, 4);
    p->tick = f->now;
    p->seq = seq;
    p->online = rc_online(f) ? (1u << DBUS_TOE) : 0;
    p->fault = c->fault | detect_fault(f);
    p->dbus = d->dbus_frames;
    p->dbus_err = d->dbus_errors;
    p->bad = d->bad_frames;
    p->tx_err = d->tx_errors;
    p->lost = d->rx_lost;
    p->dropped = dropped;
    p->gyro_z = f->gyro_z;
    p->vx = c->vx;
    p->vy = c->vy;
    p->wz = c->wz;
    p->mode = (uint8_t)c->mode;
    p->armed = c->armed;
    p->zero_ok = c->zero_ok;
    p->imu_ok = f->imu_ok;
    p->output = ROBOT_OUTPUT_ENABLE;
    p->enabled = WHEEL_ENABLE | (TRACK_ENABLE << 1) | (LIFT_ENABLE << 2) | (GIMBAL_ENABLE << 3) |
                 (FOLLOW_ENABLE << 4) | (WHEEL_BENCH << 7);
    for (i = 0; i < 2; i++)
    {
        p->rx[i] = d->can_rx[i];
        p->tx[i] = d->can_tx[i];
        p->max_ms[i] = d->max_period[i];
        p->height[i] = c->mm[i];
        p->angle[i] = g->angle[i];
        p->target[i] = g->set[i];
        p->switches[i] = f->rc.rc.s[i];
    }
#if SHOOT_ENABLE
    p->enabled |= 1u << 5;
    if (g->shoot_running)
        p->online |= 1u << 14;
    for (i = 0; i < 3; i++)
        if (f->shoot_motor[i].seen && f->now - f->shoot_motor[i].tick <
            (i == 2 ? SHOOT_MOTOR_TIMEOUT_MS : SHOOT_FRIC_FEEDBACK_MS))
            p->online |= 1u << (11 + i);
#if GIMBAL_ENABLE
    p->ch4 = f->rc.rc.ch[SHOOT_MODE_CHANNEL];
    for (i = 0; i < 3; ++i)
        p->shoot_rpm[i] = f->shoot_motor[i].speed_rpm;
#else
    /* RM01 bit 6: preserve lift heights by using idle gimbal fields when bit 2 is set. */
    p->enabled |= 1u << 6;
#if LIFT_ENABLE
    p->angle[0] = f->rc.rc.ch[SHOOT_MODE_CHANNEL];
    p->angle[1] = f->shoot_motor[0].speed_rpm;
#else
    p->height[0] = f->rc.rc.ch[SHOOT_MODE_CHANNEL];
    p->height[1] = f->shoot_motor[0].speed_rpm;
#endif
    p->target[0] = f->shoot_motor[1].speed_rpm;
    p->target[1] = f->shoot_motor[2].speed_rpm;
#endif
#endif
#if WHEEL_BENCH
    /* 台架专用：复用未启用的高度和云台目标字段，按 ID 存放目标转子 rpm。 */
    p->height[0] = c->wheel_target[0];
    p->height[1] = c->wheel_target[1];
    p->target[0] = c->wheel_target[2];
    p->target[1] = c->wheel_target[3];
#endif
    for (i = 0; i < 4; i++)
    {
        p->channels[i] = f->rc.rc.ch[i];
        p->stack_free[i] = d->stack_free[i];
    }
    for (i = 0; i < MOTOR_COUNT; i++)
    {
        const motor_measure_t *m = &f->motor[i];
        if (motor_online(f, i))
            p->online |= 1u << i;
        p->ecd[i] = m->ecd;
        p->rpm[i] = m->speed_rpm;
        p->current[i] = m->given_current;
        p->cmd[i] = i < 8 ? c->cmd[i] : g->cmd[i - 8];
        p->gap[i] = (uint16_t)(d->gap_ms[i] > 65535 ? 65535 : d->gap_ms[i]);
        p->temp[i] = m->temperate;
    }
}
