#include "robot.h"
int motor_index(unsigned bus, unsigned id)
{
    if (bus == 1 && id >= 0x201 && id <= 0x208)
        return (int)(id - 0x201);
    if (bus == 2 && id == CAN2_YAW_FEEDBACK)
        return YAW;
    if (bus == 2 && id == CAN2_PITCH_FEEDBACK)
        return PITCH;
    return -1;
}
int32_t ecd_delta(uint16_t now, uint16_t before)
{
    int32_t d = (int32_t)now - before;
    if (d > 4096)
        d -= 8192;
    if (d < -4096)
        d += 8192;
    return d;
}
static uint16_t be(const uint8_t *p)
{
    return (uint16_t)((p[0] << 8) | p[1]);
}
bool_t motor_decode(motor_measure_t *m, const uint8_t *p, uint32_t tick)
{
    uint16_t e = be(p);
    if (e >= 8192)
        return 0;
    m->last_ecd = m->seen ? m->ecd : e;
    m->ecd = e;
    m->total_ecd = (int32_t)((uint32_t)m->total_ecd + (uint32_t)ecd_delta(e, m->last_ecd));
    m->speed_rpm = (int16_t)be(p + 2);
    m->given_current = (int16_t)be(p + 4);
    m->temperate = p[6];
    m->tick = tick;
    m->seen = 1;
    return 1;
}
void pack_motor_cmd(uint8_t p[8], const int16_t cmd[4])
{
    unsigned i;
    for (i = 0; i < 4; i++)
    {
        p[2 * i] = (uint8_t)((uint16_t)cmd[i] >> 8);
        p[2 * i + 1] = (uint8_t)cmd[i];
    }
}
