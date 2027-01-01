#include "robot.h"
static uint16_t le(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}
bool_t sbus_to_rc(const uint8_t *p, uint16_t len, RC_ctrl_t *r)
{
    unsigned i;
    RC_ctrl_t x = {0};
    if (!p || !r || len != 18)
        return 0;
    for (i = 0; i < 4; i++)
    {
        unsigned bit = i * 11, k = bit / 8;
        uint32_t word = le(p + k) | ((uint32_t)p[k + 2] << 16);
        x.rc.ch[i] = (int16_t)((int)((word >> (bit % 8)) & 2047) - 1024);
        if (x.rc.ch[i] > 700 || x.rc.ch[i] < -700)
            return 0;
    }
    x.rc.s[0] = (p[5] >> 4) & 3;
    x.rc.s[1] = (p[5] >> 6) & 3;
    if (!x.rc.s[0] || !x.rc.s[1])
        return 0;
    x.rc.ch[4] = (int16_t)(le(p + 16) - 1024);
    x.mouse.x = (int16_t)le(p + 6);
    x.mouse.y = (int16_t)le(p + 8);
    x.mouse.z = (int16_t)le(p + 10);
    x.mouse.press_l = p[12];
    x.mouse.press_r = p[13];
    x.key.v = le(p + 14);
    *r = x;
    return 1;
}
fp32 rc_axis(int16_t raw)
{
    if (raw >= -RC_DEADBAND && raw <= RC_DEADBAND)
        return 0;
    return limit((raw + (raw > 0 ? -RC_DEADBAND : RC_DEADBAND)) / (RC_RANGE - RC_DEADBAND), 1);
}
