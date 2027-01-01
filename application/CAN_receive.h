#pragma once
#include "struct_typedef.h"

/* CAN2 GM6020: feedback = 0x204 + ID, voltage slot = ID - 1. */
#define CAN2_YAW_ID 1u
#define CAN2_PITCH_ID 3u
#define CAN2_YAW_FEEDBACK (0x204u + CAN2_YAW_ID)
#define CAN2_PITCH_FEEDBACK (0x204u + CAN2_PITCH_ID)
enum
{
    WHEEL1,
    WHEEL2,
    WHEEL3,
    WHEEL4,
    TRACK_L,
    TRACK_R,
    LIFT_L,
    LIFT_R,
    YAW,
    PITCH,
    MOTOR_COUNT,
    DBUS_TOE = MOTOR_COUNT
};
typedef struct
{
    uint16_t ecd, last_ecd;
    int16_t speed_rpm, given_current;
    uint8_t temperate, seen;
    int32_t total_ecd;
    uint32_t tick, online_since;
} motor_measure_t;
int motor_index(unsigned bus, unsigned id);
int32_t ecd_delta(uint16_t now, uint16_t before);
bool_t motor_decode(motor_measure_t *m, const uint8_t *data, uint32_t tick);
void pack_motor_cmd(uint8_t data[8], const int16_t cmd[4]);
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void);
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void);
