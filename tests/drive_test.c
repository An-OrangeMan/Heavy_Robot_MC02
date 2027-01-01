#include "chassis_task.h"
#include "calibrate_task.h"
#include "detect_task.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static feedback_t f;
static chassis_move_t c;
static void step(void)
{
    unsigned i;
    f.now += 2;
    f.rc_tick = f.now;
    for (i = 0; i < 4; ++i)
        f.motor[i].tick = f.now;
    chassis_step(&c, &f);
    for (i = 0; i < 8; ++i)
        assert(abs(c.cmd[i]) <= out_limit[i]);
}
static void stopped(void)
{
    unsigned i;
    for (i = 0; i < 8; ++i)
        assert(!c.cmd[i]);
}
static void start(void)
{
    unsigned i;
    memset(&f, 0, sizeof(f));
    chassis_init(&c);
    f.rc_valid = 1;
    f.now = 400;
    for (i = 0; i < 4; ++i)
        f.motor[i].seen = 1;
    f.rc.rc.ch[3] = 14;
    f.rc.rc.s[0] = RC_SW_MID;
    step();
    assert(c.armed && c.mode == NORMAL);
    for (i = 0; i < 4; ++i)
    {
        assert(c.pid[i].mode == PID_POSITION);
        assert(c.pid[i].Kp == 15000 && c.pid[i].Ki == 10 && c.pid[i].Kd == 0);
        assert(c.pid[i].max_out == 16000 && c.pid[i].max_iout == 2000);
    }
    stopped();
}
int main(void)
{
    unsigned i, j;
    int sign;
    const int expected[3][4] = {{1,1,-1,-1},{1,-1,-1,1},{1,1,1,1}};
    assert(robot_config_valid() && ROBOT_OUTPUT_ENABLE && WHEEL_ENABLE);
    assert(!WHEEL_BENCH && !TRACK_ENABLE && !LIFT_ENABLE && !GIMBAL_ENABLE);
    assert(fabsf(CHASSIS_MOTOR_RPM_TO_VECTOR_SEN * 605 - 0.25f) < 0.001f);
    assert(MAX_WHEEL_SPEED == 4 && DRIVE_BUDGET == 64000);
    start();
    chassis_init(&c);
    f.motor[3].seen = 0;
    f.rc.rc.ch[1] = 660;
    step();
    assert(!c.started && !c.send_wheels);
    stopped();
    f.motor[3].seen = 1;
    f.motor[3].online_since = f.now;
    step();
    assert(!c.started);
    for (i = 0; i < 4; i++) step();
    assert(c.armed && c.mode == NORMAL);
    assert(fabsf(c.vx - 3.96f * 0.002f / (0.002f + CHASSIS_ACCEL_X_NUM)) < 0.00001f);
    f.rc.rc.ch[1] = 10;
    step();
    assert(c.vx == 0);
    for (j = 0; j < 3; ++j)
        for (sign = -1; sign <= 1; sign += 2)
        {
            start();
            f.rc.rc.ch[j] = sign * 660;
            for (i = 0; i < 700; ++i)
                step();
            assert(fabsf((j == 0 ? -c.vy : j == 1 ? c.vx : -c.wz) * sign -
                         (j == 0 ? 1.5f : j == 1 ? 2.0f : 6.6f)) < 0.001f);
            assert(c.mode == NORMAL && !c.fault);
            for (i = 0; i < 4; ++i)
                assert(c.cmd[i] == 16000 * sign * expected[j][i]);
            f.rc.rc.ch[j] = 0;
            step();
            assert(c.vx == 0 && c.vy == 0 && c.wz == 0);
        }
    start();
    f.rc.rc.ch[1] = 660;
    f.rc.rc.s[0] = RC_SW_DOWN;
    f.motor[0].speed_rpm = 500;
    step();
    assert(c.mode == CHASSIS_NO_MOVE && c.cmd[0] < 0 && c.pid[0].set == 0);
    f.rc_valid = 0;
    step();
    stopped();
    assert(c.send_wheels && !c.armed);
    f.rc_valid = 1;
    f.rc_since = f.now;
    f.rc.rc.s[0] = RC_SW_MID;
    for (i = 0; i < 19; ++i) step();
    stopped();
    step();
    assert(c.armed && c.vx > 0);
    f.now = f.rc_tick + 30;
    assert(rc_online(&f));
    ++f.now;
    assert(!rc_online(&f));
    start();
    f.motor[1].tick = f.now - 10;
    assert(motor_online(&f, 1));
    f.motor[1].tick--;
    assert(!motor_online(&f, 1));
    f.motor[1].seen = 0;
    f.rc.rc.ch[1] = 500;
    step();
    assert(c.send_wheels && c.cmd[0] > 0 && !c.fault && detect_fault(&f) == F_MOTOR);
    for (i = 0; i < 4; ++i) f.motor[i].seen = 0;
    step();
    assert(!c.send_wheels);
    stopped();
    for (i = 0; i < 4; ++i) f.motor[i].seen = 1;
    f.motor[1].temperate = 71;
    f.motor[1].speed_rpm = 11000;
    step();
    assert(c.armed && !c.fault && !detect_fault(&f));
    f.rc.rc.ch[0] = f.rc.rc.ch[2] = 660;
    for (i = 0; i < 500; ++i) step();
    for (i = 0; i < 4; ++i) assert(fabsf(c.pid[i].set) <= 4.00001f);
    puts("Standard chassis: filter, six directions, limits, no-move, startup, loss, recovery passed");
}
