#pragma once
#include "robot_io.h"

/* RM01 小端定长帧，CRC 覆盖前 242 字节。不直接传输 HAL 或内部控制结构。 */
typedef struct
{
    uint8_t magic[4];
    uint32_t tick, seq, online, fault;
    uint32_t rx[2], tx[2], dbus, dbus_err, bad, tx_err, lost, dropped, max_ms[2];
    fp32 height[2], angle[2], target[2], gyro_z, vx, vy, wz;
    uint8_t mode, armed, zero_ok, imu_ok, switches[2], output, enabled;
    int16_t channels[4];
    uint16_t stack_free[4], ecd[10];
    int16_t rpm[10], current[10], cmd[10];
    uint16_t gap[10];
    uint8_t temp[10];
    uint16_t crc;
} debug_frame_t;
typedef char frame_size_check[(sizeof(debug_frame_t) == 244 && offsetof(debug_frame_t, crc) == 242) ? 1 : -1];

void debug_frame_fill(debug_frame_t *p, const feedback_t *f, const chassis_move_t *c,
                      const gimbal_control_t *g, const volatile robot_debug_t *d, uint32_t seq,
                      uint32_t dropped);
uint16_t debug_crc(const debug_frame_t *p);
void debug_uart_init(void);
void debug_uart_publish(const feedback_t *f, const chassis_move_t *c, const gimbal_control_t *g);
