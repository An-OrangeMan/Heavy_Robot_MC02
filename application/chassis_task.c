#include "chassis_task.h"
#include "chassis_behaviour.h"
#include "chassis_power_control.h"
#include "lift_control.h"
#include "climb_control.h"
#include "detect_task.h"
#include "calibrate_task.h"
#include "gimbal_task.h"
void chassis_init(chassis_move_t *c)
{
    unsigned i;
    const fp32 gains[3][3] = {WHEEL_PID, TRACK_PID, LIFT_PID};
    memset(c, 0, sizeof(*c));
#if !STANDARD_CHASSIS || TRACK_ENABLE || LIFT_ENABLE
    if (!robot_config_valid())
        c->fault = F_CONFIG;
#endif
    for (i = 0; i < 8; i++)
    {
        fp32 max_iout = out_limit[i] * 0.25f;
#if !WHEEL_BENCH
        if (i < 4)
            max_iout = M3505_MOTOR_SPEED_PID_MAX_IOUT;
#endif
        PID_init(&c->pid[i], PID_POSITION,
                 gains[i < 4   ? 0
                       : i < 6 ? 1
                               : 2],
                 out_limit[i], max_iout);
    }
}
/* 顶视 X 型，vx 前、vy 左、r 逆时针。电机符号需架空核对。 */
void mix_wheels(fp32 vx, fp32 vy, fp32 r, fp32 w[4])
{
    w[0] = vx - vy - r;  /* ID1 左前 */
    w[1] = -vx - vy - r; /* ID2 右前 */
    w[2] = -vx + vy - r; /* ID3 右后 */
    w[3] = vx + vy - r;  /* ID4 左后 */
}
void chassis_vector_to_mecanum_wheel_speed(fp32 vx, fp32 vy, fp32 wz, fp32 w[4])
{
    mix_wheels(vx, vy, (CHASSIS_WHEEL_BASE + CHASSIS_WHEEL_TRACK) * 0.0005f * wz, w);
}
#if STANDARD_CHASSIS
/* standard_robot: filter first, constrain the two translation axes independently. */
static fp32 filtered_axis(int16_t ch, fp32 scale, fp32 tau, fp32 previous, int16_t deadband)
{
    const fp32 dt = CHASSIS_CONTROL_TIME_MS * 0.001f;
    if (ch <= deadband && ch >= -deadband)
        return 0;
    return tau / (tau + dt) * previous + dt / (tau + dt) * (ch * scale);
}
void chassis_step(chassis_move_t *c, const feedback_t *f)
{
    unsigned i;
    fp32 w[4], peak = MAX_WHEEL_SPEED;
    mode_t_rm before = c->mode;
    memset(c->cmd, 0, sizeof(c->cmd));
    chassis_behaviour_mode_set(c, f);
    c->vx = c->vy = c->wz = 0;
    if (before != c->mode)
    {
        c->hold = 0;
        c->follow_active = 0;
        if (c->mode != NORMAL && c->mode != CLIMB)
            c->filtered_x = c->filtered_y = 0;
        if (!c->armed || c->mode == NORMAL)
            for (i = TRACK_L; i <= TRACK_R; ++i)
                PID_clear(&c->pid[i]);
    }
    /* 无麦轮反馈时也允许独立操作滑轨，不启动行驶或履带。 */
    if (!c->armed || !c->send_wheels)
    {
        lift_control(c, f);
        return;
    }
    if (c->mode == NORMAL || c->mode == CLIMB)
    {
        c->filtered_x = filtered_axis(f->rc.rc.ch[RC_LEFT_Y], CHASSIS_VX_RC_SEN, CHASSIS_ACCEL_X_NUM, c->filtered_x, RC_DEADBAND);
        c->filtered_y = filtered_axis(f->rc.rc.ch[RC_LEFT_X], -CHASSIS_VY_RC_SEN, CHASSIS_ACCEL_Y_NUM, c->filtered_y, CHASSIS_RC_DEADLINE);
        c->vx = limit(c->filtered_x, NORMAL_MAX_CHASSIS_SPEED_X);
        c->vy = limit(c->filtered_y, NORMAL_MAX_CHASSIS_SPEED_Y);
        if (c->mode == CLIMB || !GIMBAL_ENABLE)
            c->wz = -CHASSIS_WZ_RC_SEN * f->rc.rc.ch[RC_RIGHT_X];
        else if (FOLLOW_ENABLE && !c->fault && gimbal_feedback_ready(f))
        {
            /* 左杆在云台坐标系中给速，旋转到底盘坐标系后再做麦轮解算。 */
            fp32 yaw = joint_angle(f, YAW);
            fp32 cs = cosf(yaw), sn = sinf(yaw);
            fp32 forward = c->vx;
            c->vx = forward * cs - c->vy * sn;
            c->vy = forward * sn + c->vy * cs;
            if (rc_axis(f->rc.rc.ch[RC_RIGHT_X]) != 0)
                c->follow_active = 1;
            if (c->follow_active && fabsf(yaw) > FOLLOW_DEADBAND)
                c->wz = limit(FOLLOW_KP * yaw, FOLLOW_WZ_MAX);
        }
        else
            c->follow_active = 0;
    }
    chassis_vector_to_mecanum_wheel_speed(c->vx, c->vy, c->wz, w);
    for (i = 0; i < 4; ++i)
        if (fabsf(w[i]) > peak)
            peak = fabsf(w[i]);
    for (i = 0; i < 4; ++i)
        c->cmd[i] = motor_pid(&c->pid[i], i, rpm(f, i) * CHASSIS_MOTOR_RPM_TO_VECTOR_SEN,
                              w[i] * MAX_WHEEL_SPEED / peak);
    /* 官方四轮电流预算只用于四个麦轮。 */
    chassis_power_control(c);
    if (TRACK_ENABLE && c->mode == CLIMB && motor_online(f, TRACK_L) && motor_online(f, TRACK_R))
    {
        /* 麦轮饱和时，履带使用同一缩放后的纵向和转向速度。 */
        c->vx *= MAX_WHEEL_SPEED / peak;
        c->vy *= MAX_WHEEL_SPEED / peak;
        c->wz *= MAX_WHEEL_SPEED / peak;
        climb_control(c, f);
    }
    else
    {
        PID_clear(&c->pid[TRACK_L]);
        PID_clear(&c->pid[TRACK_R]);
    }
    lift_control(c, f);
}
#elif !WHEEL_BENCH
static void chassis_set_contorl(chassis_move_t *c, const feedback_t *f)
{
    fp32 vx = rc_axis(f->rc.rc.ch[RC_LEFT_Y]) * CHASSIS_MAX_SPEED;
    fp32 vy = -rc_axis(f->rc.rc.ch[RC_LEFT_X]) * CHASSIS_MAX_SPEED;
    fp32 wz = 0;
    if (c->mode == CLIMB)
        wz = -rc_axis(f->rc.rc.ch[RC_RIGHT_X]) * CHASSIS_MAX_WZ;
    else if (FOLLOW_ENABLE)
    {
        /* 云台坐标转车体坐标，正角为向左。越阶退出时先保持，首次拨 Yaw 后跟随。 */
        fp32 angle = joint_angle(f, YAW);
        fp32 sn = sinf(angle), cs = cosf(angle);
        fp32 forward = vx;
        vx = cs * forward - sn * vy;
        vy = sn * forward + cs * vy;
        if (rc_axis(f->rc.rc.ch[RC_RIGHT_X]) != 0)
            c->follow_active = 1;
        if (c->follow_active && fabsf(angle) > FOLLOW_DEADBAND)
            wz = limit(FOLLOW_KP * angle, CHASSIS_MAX_WZ);
    }
    else if (!GIMBAL_ENABLE)
        wz = -rc_axis(f->rc.rc.ch[RC_RIGHT_X]) * CHASSIS_MAX_WZ;
    /* 全部回中立即给零速度目标，实际减速受电流限幅和负载影响。 */
    if (vx == 0 && vy == 0 && wz == 0)
    {
        c->vx = c->vy = c->wz = 0;
        return;
    }
    c->vx = approach(c->vx, vx, CHASSIS_ACCEL * 0.002f);
    c->vy = approach(c->vy, vy, CHASSIS_ACCEL * 0.002f);
    c->wz = approach(c->wz, wz, CHASSIS_ALPHA * 0.002f);
}
void chassis_step(chassis_move_t *c, const feedback_t *f)
{
    unsigned i;
    fp32 w[4], peak = CHASSIS_MAX_SPEED;
    mode_t_rm before = c->mode;
    memset(c->cmd, 0, sizeof(c->cmd));
    chassis_behaviour_mode_set(c, f);
    if (c->mode != before)
    {
        c->vx = c->vy = c->wz = c->lift_stick_rpm = 0;
        c->hold = 0;
        c->follow_active = 0;
        for (i = 0; i < (active(c->mode) ? LIFT_L : 8); i++)
            PID_clear(&c->pid[i]);
    }
    if (!active(c->mode))
        return;
    if (c->mode == NORMAL || c->mode == CLIMB)
    {
        chassis_set_contorl(c, f);
        if (WHEEL_ENABLE)
        {
            chassis_vector_to_mecanum_wheel_speed(c->vx, c->vy, c->wz, w);
            for (i = 0; i < 4; i++)
                if (fabsf(w[i]) > peak)
                    peak = fabsf(w[i]);
            for (i = 0; i < 4; i++)
            {
                fp32 target = w[i] * CHASSIS_MAX_SPEED / peak;
                fp32 actual = rpm(f, i) * CHASSIS_MOTOR_RPM_TO_VECTOR_SEN;
                if (fabsf(actual) > 1.15f * CHASSIS_MAX_SPEED)
                    c->fault |= F_OVERSPEED;
                if (target == 0)
                    c->pid[i].Iout = 0;
                if (target == 0 && fabsf(actual) < 0.005f)
                    PID_clear(&c->pid[i]);
                else
                    c->cmd[i] = motor_pid(&c->pid[i], i, actual, target);
            }
        }
        climb_control(c, f);
    }
    lift_control(c, f);
    if (c->fault)
    {
        c->mode = FAULT;
        c->armed = 0;
        memset(c->cmd, 0, sizeof(c->cmd));
        return;
    }
    chassis_power_control(c);
}

#endif
