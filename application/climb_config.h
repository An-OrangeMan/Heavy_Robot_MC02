#pragma once
/* CAN1 5/6 前履带，7/8 后滑轨。除原装 19:1 外均为未标定的空载初值。
 * 方向填 +1 或 -1，正方向分别为车辆前进、后轮滑轨伸出。 */
#define TRACK_LEFT_DIR   1
#define TRACK_RIGHT_DIR  (-1)
#define LIFT_LEFT_DIR    1
#define LIFT_RIGHT_DIR   (-1)

/* 履带主动轮有效节径、左右中心距 (mm)。额外减速比 = 减速箱输出转数 / 主动轮转数。 */
#define CLIMB_WHEEL_DIAMETER 100.0f
#define CLIMB_TRACK_WIDTH 465.0f
#define CLIMB_EXTRA_RATIO 1.0f
#define CLIMB_REDUCTION_RATIO (19.0f * CLIMB_EXTRA_RATIO)
#define CLIMB_SPEED_RATIO 1.0f
#define CLIMB_MAX_SPEED 2.0f /* m/s */
#define TRACK_PID {15000.0f, 10.0f, 0.0f} /* m/s */
#define TRACK_CURRENT_MAX 16000

/* 齿轮分度圆直径 = 模数(mm) × 齿数。已知直径可直接替换表达式。 */
#define LIFT_GEAR_MODULE 1.0f
#define LIFT_GEAR_TEETH 20
#define LIFT_PITCH_DIAMETER (LIFT_GEAR_MODULE * LIFT_GEAR_TEETH)
#define LIFT_REDUCTION_RATIO 19.0f
/* 右杆满量程对应的转子转速。初值沿用原 30 mm/s、20 mm 节径和 19:1 的等效转速。 */
#define LIFT_STICK_RPM 545.0f
#define LIFT_HOLD_KP 6.0f /* 1/s */
#define LIFT_PID {6.2f, 0.02f, 0.0f} /* 转子 RPM 速度环初值，2 ms 周期 */
#define LIFT_CURRENT_MAX 16000 /* 每台 C620 的电流指令幅值上限 */
