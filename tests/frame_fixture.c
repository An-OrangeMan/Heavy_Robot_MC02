#include "debug_uart.h"
#include <stdio.h>
int main(int argc, char **argv)
{
    feedback_t f = {0};
    chassis_move_t c = {0};
    gimbal_control_t g = {0};
    robot_debug_t d = {0};
    debug_frame_t frame = {0};
    FILE *out;
    unsigned i;
    if (argc != 2 || !(out = fopen(argv[1], "wb")))
        return 1;
    f.rc_valid = 1;
    f.rc.rc.ch[2] = -321;
    f.rc.rc.s[0] = RC_SW_UP;
    f.motor[YAW].seen = 1;
    f.motor[YAW].speed_rpm = -96;
    f.motor[YAW].ecd = 8191;
    f.motor[YAW].temperate = 34;
    c.mode = CLIMB;
#if WHEEL_BENCH
    c.wheel_target[0] = 101;
    c.wheel_target[1] = -102;
    c.wheel_target[2] = -103;
    c.wheel_target[3] = 104;
#endif
    c.mm[0] = 17.25f;
    c.cmd[7] = -500;
    g.set[1] = -0.25f;
    d.gap_ms[1] = 90000;
    d.can_rx[1] = 70000;
    for (i=0; i<3; i++)
    {
        f.now = f.rc_tick = f.motor[YAW].tick = 50 * (i+1);
        debug_frame_fill(&frame, &f, &c, &g, &d, i, 0);
        frame.crc = debug_crc(&frame);
        if(fwrite(&frame, sizeof(frame), 1, out)!=1) return 2;
    }
    return fclose(out);
}
