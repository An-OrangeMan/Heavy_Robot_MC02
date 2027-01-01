#include "chassis_power_control.h"
/* 台架指令总量约束，不替代裁判功率测量。 */
void chassis_power_control(chassis_move_t *c)
{
    int32_t sum = 0;
    unsigned i;
    for (i = 0; i < 8; i++)
        sum += c->cmd[i] < 0 ? -c->cmd[i] : c->cmd[i];
    if (sum > DRIVE_BUDGET && sum > 0)
        for (i = 0; i < 8; i++)
            c->cmd[i] = (int16_t)((fp32)c->cmd[i] * DRIVE_BUDGET / sum);
}
