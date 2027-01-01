#include "main.h"
#include "cmsis_os.h"
#include "task.h"
#include "robot_io.h"
#include "debug_uart.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "shoot.h"
#include "detect_task.h"
#include "INS_task.h"

static chassis_move_t chassis_move;
static gimbal_control_t gimbal_control;
static volatile mode_t_rm mode;
static osThreadId workers[4];
static StaticTask_t idle_tcb, timer_tcb;
static StackType_t idle_stack[configMINIMAL_STACK_SIZE], timer_stack[configTIMER_TASK_STACK_DEPTH];
void vApplicationGetIdleTaskMemory(StaticTask_t **t, StackType_t **s, uint32_t *n)
{
    *t = &idle_tcb;
    *s = idle_stack;
    *n = configMINIMAL_STACK_SIZE;
}
void vApplicationGetTimerTaskMemory(StaticTask_t **t, StackType_t **s, uint32_t *n)
{
    *t = &timer_tcb;
    *s = timer_stack;
    *n = configTIMER_TASK_STACK_DEPTH;
}

static void period(unsigned i, uint32_t *last, uint32_t now)
{
    if (now - *last > robot_debug.max_period[i])
        robot_debug.max_period[i] = now - *last;
    *last = now;
}
void chassis_task(void const *arg)
{
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = HAL_GetTick();
    feedback_t f;
    (void)arg;
#if STANDARD_CHASSIS
    osDelay(CHASSIS_TASK_INIT_TIME);
    wake = xTaskGetTickCount();
    last = HAL_GetTick();
#endif
    for (;;)
    {
        robot_snapshot(&f);
        period(0, &last, f.now);
        chassis_step(&chassis_move, &f);
        mode = chassis_move.mode;
#if STANDARD_CHASSIS
        if (chassis_move.send_wheels || (LIFT_ENABLE && (f.motor[LIFT_L].seen || f.motor[LIFT_R].seen)))
#endif
            CAN_cmd_chassis(chassis_move.cmd);
        vTaskDelayUntil(&wake, CHASSIS_CONTROL_TIME_MS);
    }
}
void gimbal_task(void const *arg)
{
#if SHOOT_ENABLE
    uint32_t last_shoot = 0;
#endif
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = HAL_GetTick();
    feedback_t f;
    (void)arg;
    for (;;)
    {
        robot_snapshot(&f);
        period(1, &last, f.now);
        /* 模式由底盘任务统一发布，避免上档的升降杆量被积分进 Pitch。 */
        {
            mode_t_rm selected = mode;
            if (!rc_online(&f) || chassis_move.fault || f.rc.rc.s[0] == RC_SW_DOWN)
                selected = STOP;
            else if (selected == NORMAL && f.rc.rc.s[0] == RC_SW_UP)
                selected = CLIMB;
            gimbal_step(&gimbal_control, &f, selected);
        }
        CAN_cmd_gimbal(gimbal_control.cmd);
#if SHOOT_ENABLE
        if (f.now - last_shoot >= SHOOT_CONTROL_TIME)
        {
            last_shoot = f.now;
            shoot_control_loop(&f);
            gimbal_control.shoot_running = shoot_control.shoot_mode == SHOOT_RUN;
            CAN_cmd_shoot(shoot_control.cmd);
        }
#endif
        vTaskDelayUntil(&wake, GIMBAL_CONTROL_TIME);
    }
}
void detect_task(void const *arg)
{
    unsigned i;
    feedback_t f;
    (void)arg;
    for (;;)
    {
        uint16_t mask = 0;
        robot_snapshot(&f);
        for (i = 0; i < MOTOR_COUNT; i++)
            if (motor_online(&f, i))
                mask |= (1u << i);
        if (rc_online(&f))
            mask |= 1u << DBUS_TOE;
        robot_debug.online_mask = mask;
        robot_debug.imu_ok = f.imu_ok;
        robot_debug.fault = chassis_move.fault | detect_fault(&f);
        robot_debug.mode = (uint8_t)mode;
        robot_debug.armed = chassis_move.armed;
        robot_debug.zero_ok = chassis_move.zero_ok;
        for (i = 0; i < 2; i++)
        {
            robot_debug.height[i] = chassis_move.mm[i];
            robot_debug.angle[i] = gimbal_control.angle[i];
        }
        osDelay(DETECT_CONTROL_TIME);
    }
}
/* 50 ms 更新 Keil Watch 和专用 USART1 DMA 输出。 */
static void debug_task(void const *arg)
{
    TickType_t wake = xTaskGetTickCount();
    unsigned i;
    feedback_t f;
    (void)arg;
    for (;;)
    {
        robot_snapshot(&f);
        for (i = 0; i < 4; i++)
        {
            robot_debug.channels[i] = f.rc.rc.ch[i];
            robot_debug.stack_free[i] = (uint16_t)uxTaskGetStackHighWaterMark(workers[i]);
        }
        for (i = 0; i < 2; i++)
            robot_debug.switches[i] = f.rc.rc.s[i];
        for (i = 0; i < MOTOR_COUNT; i++)
        {
            robot_debug.ecd[i] = f.motor[i].ecd;
            robot_debug.rpm[i] = f.motor[i].speed_rpm;
            robot_debug.current[i] = f.motor[i].given_current;
        }
        debug_uart_publish(&f, &chassis_move, &gimbal_control);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
    }
}
void MX_FREERTOS_Init(void)
{
    osThreadDef(ChassisTask, chassis_task, osPriorityAboveNormal, 0, 512);
    osThreadDef(gimbalTask, gimbal_task, osPriorityHigh, 0, 512);
    osThreadDef(DETECT, detect_task, osPriorityNormal, 0, 384);
    osThreadDef(imuTask, INS_task, osPriorityNormal, 0, 512);
    osThreadDef(DebugTask, debug_task, osPriorityLow, 0, 384);
    robot_io_init();
    debug_uart_init();
    chassis_init(&chassis_move);
    gimbal_init(&gimbal_control);
#if SHOOT_ENABLE
    shoot_init();
#endif
    workers[0] = osThreadCreate(osThread(ChassisTask), NULL);
    workers[1] = osThreadCreate(osThread(gimbalTask), NULL);
    workers[2] = osThreadCreate(osThread(DETECT), NULL);
    workers[3] = osThreadCreate(osThread(imuTask), NULL);
    if (!workers[0] || !workers[1] || !workers[2] || !workers[3] ||
        !osThreadCreate(osThread(DebugTask), NULL))
        Error_Handler();
}
