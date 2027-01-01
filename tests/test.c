#include "chassis_task.h"
#include "gimbal_task.h"
#include "lift_control.h"
#include "detect_task.h"
#include "calibrate_task.h"
#include <stdio.h>
#include <stdlib.h>
static unsigned checks;
#define CHECK(x)                                                                                             \
    do                                                                                                       \
    {                                                                                                        \
        ++checks;                                                                                            \
        if (!(x))                                                                                            \
        {                                                                                                    \
            fprintf(stderr, "FAIL %d: %s\n", __LINE__, #x);                                                  \
            exit(1);                                                                                         \
        }                                                                                                    \
    } while (0)
static feedback_t f;
static chassis_move_t c;
static gimbal_control_t g;
static void tick(void)
{
    unsigned i;
    f.now += 2;
    f.rc_tick = f.now;
    for (i = 0; i < 10; i++)
        f.motor[i].tick = f.now;
    chassis_step(&c, &f);
    gimbal_step(&g, &f, c.mode);
}
static void prepare(void)
{
    unsigned i;
    memset(&f, 0, sizeof(f));
    chassis_init(&c);
    gimbal_init(&g);
    f.rc_valid = 1;
    for (i = 0; i < 10; i++)
        f.motor[i].seen = 1;
    f.rc.rc.s[0] = RC_SW_DOWN;
    f.rc.rc.s[1] = RC_SW_MID;
    for (i = 0; i < 100; i++)
        tick();
    CHECK(!c.zero_ok);
    f.rc.rc.s[1] = RC_SW_UP;
    tick();
    CHECK(c.armed && c.zero_ok && c.mode == STOP);
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    CHECK(c.mode == NORMAL);
}
int main(void)
{
    unsigned i;
    fp32 w[4];
    RC_ctrl_t rc;
    uint8_t raw[18] = {0, 4, 32, 0, 1, 0x58};
    int16_t cmd[4] = {-1, 0, 256, -300};
    uint8_t bytes[8];
    motor_measure_t m = {0};
    CHECK(robot_config_valid());
    CHECK(motor_index(1, 0x205) == TRACK_L && motor_index(2, 0x205) == YAW);
    CHECK(motor_index(1, 0x208) == LIFT_R && motor_index(2, 0x207) == PITCH);
    CHECK(ecd_delta(0, 8191) == 1 && ecd_delta(8191, 0) == -1);
    CHECK(!sbus_to_rc(raw, 17, &rc));
    CHECK(sbus_to_rc(raw, 18, &rc));
    for (i = 0; i < 4; i++)
        CHECK(rc.rc.ch[i] == 0);
    CHECK(rc.rc.s[0] == 1 && rc.rc.s[1] == 1);
    raw[5] = 8;
    CHECK(!sbus_to_rc(raw, 18, &rc));
    pack_motor_cmd(bytes, cmd);
    CHECK(bytes[0] == 255 && bytes[4] == 1 && bytes[7] == 212);
    bytes[0] = 31;
    bytes[1] = 255;
    bytes[2] = 255;
    bytes[3] = 252;
    CHECK(motor_decode(&m, bytes, 1) && m.speed_rpm == -4);
    bytes[0] = 0;
    bytes[1] = 0;
    CHECK(motor_decode(&m, bytes, 2) && m.total_ecd == 1);
    chassis_vector_to_mecanum_wheel_speed(1, 0, 0, w);
    CHECK(w[0] == 1 && w[1] == -1 && w[2] == -1 && w[3] == 1);
    CHECK(!ROBOT_OUTPUT_ENABLE);
    if (!WHEEL_ENABLE)
    {
        chassis_init(&c);
        gimbal_init(&g);
        for (i = 0; i < 3; i++)
        {
            f.rc_valid = 1;
            f.rc.rc.s[0] = 2 - i % 2;
            tick();
        }
        for (i = 0; i < 8; i++)
            CHECK(!c.cmd[i]);
        CHECK(!g.cmd[0] && !g.cmd[1]);
        printf("Passive profile: %u checks passed\n", checks);
        return 0;
    }
    prepare();
    chassis_init(&c);
    f.rc.rc.s[0] = RC_SW_DOWN;
    f.cold_start = 1;
    for (i = 0; i < 100; i++)
        tick();
    CHECK(c.zero_ok && c.armed);
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    CHECK(c.mode == NORMAL);
    f.motor[YAW].ecd = 400;
    f.rc.rc.ch[2] = 500;
    f.rc.rc.ch[3] = 500;
    f.rc.rc.ch[1] = 600;
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    CHECK(c.mode == CLIMB && c.cmd[LIFT_L] > 0 && c.cmd[LIFT_R] > 0 && c.wz < 0);
    CHECK(c.cmd[TRACK_L] != 0 && fabsf(g.set[0] - 400 * ECD_TO_RAD) < 0.0001f);
    f.motor[LIFT_L].total_ecd = f.motor[LIFT_R].total_ecd = 8192;
    f.rc.rc.ch[3] = 0;
    tick();
    CHECK(c.hold && fabsf(c.height_set - 3.307f) < 0.01f);
    f.motor[LIFT_L].total_ecd += 800;
    tick();
    CHECK(c.cmd[LIFT_L] < c.cmd[LIFT_R]);
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    CHECK(c.mode == RETRACT && c.cmd[LIFT_L] < 0 && c.cmd[LIFT_R] < 0);
    for (i = 0; i < 6; i++)
        CHECK(!c.cmd[i]);
    f.motor[LIFT_L].total_ecd = f.motor[LIFT_R].total_ecd = 0;
    for (i = 0; i < LIFT_SETTLE_SAMPLES; i++)
        tick();
    CHECK(c.mode == WAIT_CENTER);
    memset(f.rc.rc.ch, 0, sizeof(f.rc.rc.ch));
    tick();
    CHECK(c.mode == NORMAL && c.wz == 0 && fabsf(g.set[0] - g.angle[0]) < 0.0001f);
    f.rc.rc.ch[3] = 660;
    for (i = 0; i < 500; i++)
        tick();
    CHECK(fabsf(g.set[1] - 20 * RAD_PER_DEG) < 0.0001f);
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    f.motor[LIFT_L].total_ecd = 10000;
    tick();
    CHECK(c.mode == FAULT && (c.fault & F_SKEW));
    for (i = 0; i < 8; i++)
        CHECK(!c.cmd[i]);
    prepare();
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    f.motor[LIFT_L].total_ecd = f.motor[LIFT_R].total_ecd = 8192;
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    f.rc.rc.s[0] = RC_SW_DOWN;
    tick();
    CHECK(c.mode == STOP && !c.cmd[LIFT_L]);
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    f.now += LIFT_RETURN_TIMEOUT_MS;
    tick();
    CHECK(c.mode == FAULT && (c.fault & F_TIMEOUT));
    prepare();
    f.rc_valid = 0;
    tick();
    CHECK(!c.armed && c.mode == STOP);
    f.rc_valid = 1;
    tick();
    CHECK(c.mode == STOP);
    prepare();
    f.motor[LIFT_R].seen = 0;
    tick();
    CHECK(c.mode == FAULT && (c.fault & F_MOTOR));
    prepare();
    f.rc.rc.s[0] = RC_SW_UP;
    f.rc.rc.ch[3] = 660;
    f.motor[LIFT_L].given_current = 200;
    for (i = 0; i < 130; i++)
        tick();
    CHECK(c.fault & F_BLOCK);
    prepare();
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    f.rc.rc.ch[3] = -660;
    tick();
    CHECK(c.cmd[LIFT_L] == 0 && c.cmd[LIFT_R] == 0);
    f.motor[LIFT_L].total_ecd = f.motor[LIFT_R].total_ecd = 300000;
    tick();
    CHECK(c.mode == FAULT && (c.fault & F_RANGE));
    prepare();
    f.now += DBUS_TIMEOUT_MS;
    CHECK(!rc_online(&f));
    f.rc_tick = 0xfffffff0u;
    f.now = 5;
    CHECK(rc_online(&f));
    prepare();
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    f.motor[LIFT_L].total_ecd = f.motor[LIFT_R].total_ecd = 8192;
    f.rc.rc.s[0] = RC_SW_MID;
    tick();
    CHECK(c.mode == RETRACT);
    f.rc_valid = 0;
    tick();
    CHECK(c.mode == STOP && !c.armed);
    prepare();
    f.imu_ok = 0;
    f.rc.rc.ch[1] = 500;
    f.motor[YAW].ecd = 1024;
    tick();
    CHECK(c.vx > 0 && c.vy > 0 && c.wz == 0);
    f.rc.rc.ch[1] = 0;
    f.rc.rc.ch[2] = -400;
    f.motor[YAW].ecd = 250;
    tick();
    CHECK(c.follow_active && c.wz > 0 && g.set[0] > 0);
    {
        fp32 previous = g.set[0];
        f.rc.rc.ch[2] = 0;
        f.imu_ok = 1;
        f.gyro_z = -4;
        tick();
        CHECK(g.set[0] < previous && g.set[0] >= 0);
    }
    f.motor[YAW].ecd = 8191;
    for (i = 0; i < 250; i++)
        tick();
    CHECK(c.wz == 0 && g.set[0] == 0);
    f.imu_ok = 0;
    f.rc.rc.ch[2] = 400;
    f.motor[YAW].ecd = 8192 - 250;
    tick();
    CHECK(c.wz < 0 && g.set[0] < 0);
    f.motor[YAW].ecd = 250;
    f.rc.rc.s[0] = RC_SW_UP;
    tick();
    CHECK(!c.follow_active);
    f.rc.rc.s[0] = RC_SW_MID;
    f.rc.rc.ch[2] = 0;
    tick();
    CHECK(c.mode == NORMAL && !c.follow_active && c.wz == 0);
    f.rc.rc.ch[3] = -660;
    for (i = 0; i < 500; i++)
        tick();
    CHECK(fabsf(g.set[1] + 10 * RAD_PER_DEG) < 0.0001f);
    CHECK(c.wz == 0 && fabsf(g.set[0] - 250 * ECD_TO_RAD) < 0.0001f);
    f.rc.rc.s[0] = RC_SW_DOWN;
    tick();
    CHECK(!g.cmd[0] && !g.cmd[1] && c.mode == STOP);
    printf("Simulated feedback: %u checks passed\n", checks);
}
