#pragma once
#include "struct_typedef.h"
enum
{
    RC_SW_UP = 1,
    RC_SW_DOWN = 2,
    RC_SW_MID = 3
};
/* DT7 原始 DBUS 通道，诊断输出和台架仍按原始顺序。 */
enum
{
    RC_RIGHT_X = 0,
    RC_RIGHT_Y = 1,
    RC_LEFT_X = 2,
    RC_LEFT_Y = 3
};
typedef struct
{
    struct
    {
        int16_t ch[5];
        uint8_t s[2];
    } rc;
    struct
    {
        int16_t x, y, z;
        uint8_t press_l, press_r;
    } mouse;
    struct
    {
        uint16_t v;
    } key;
} RC_ctrl_t;
bool_t sbus_to_rc(const uint8_t *data, uint16_t len, RC_ctrl_t *rc);
const RC_ctrl_t *get_remote_control_point(void);
fp32 rc_axis(int16_t raw);
