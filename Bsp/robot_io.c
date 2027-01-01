#include "robot_io.h"
#include "fdcan.h"
#include "usart.h"
#include "INS_task.h"
#include "detect_task.h"
#include "cmsis_os.h"
#include "task.h"

volatile robot_debug_t robot_debug;
static feedback_t input; /* IRQ 写入；任务仅读取临界区快照。 */
static UART_HandleTypeDef dbus;
static DMA_HandleTypeDef dma_rx;
/* 当前工程 RW_IRAM2 使用 AXI SRAM。编译后及启动时均验证地址。 */
static uint8_t rx[64] __attribute__((aligned(32)));
static volatile uint8_t restart_rx;
const RC_ctrl_t *get_remote_control_point(void)
{
    return &input.rc;
}
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return i < 8 ? &input.motor[i] : NULL;
}
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
    return &input.motor[YAW];
}
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &input.motor[PITCH];
}

static void start_rx(void)
{
    restart_rx = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&dbus, rx, sizeof(rx)) != HAL_OK)
    {
        restart_rx = 1;
        return;
    }
    __HAL_DMA_DISABLE_IT(&dma_rx, DMA_IT_HT);
}
void UART5_IRQHandler(void)
{
    HAL_UART_IRQHandler(&dbus);
}
void DMA1_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&dma_rx);
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t n)
{
    if (h != &dbus)
        return;
    if (sbus_to_rc(rx, n, &input.rc))
    {
        uint32_t now = HAL_GetTick();
        if (!input.rc_valid || now - input.rc_tick > DBUS_TIMEOUT_MS)
            input.rc_since = now;
        input.rc_tick = now;
        input.rc_valid = 1;
        robot_debug.dbus_frames++;
    }
    else
    {
        input.rc_valid = 0;
        robot_debug.dbus_errors++;
    }
    start_rx();
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h == &dbus)
    {
        input.rc_valid = 0;
        robot_debug.dbus_errors++;
        restart_rx = 1;
    }
}
static void dbus_init(void)
{
    GPIO_InitTypeDef pin = {0};
    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    pin.Pin = GPIO_PIN_2;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_PULLUP;
    pin.Speed = GPIO_SPEED_FREQ_HIGH;
    pin.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOD, &pin);
    dbus.Instance = UART5;
    dbus.Init.BaudRate = 100000;
    dbus.Init.WordLength = UART_WORDLENGTH_9B;
    dbus.Init.StopBits = UART_STOPBITS_2;
    dbus.Init.Parity = UART_PARITY_EVEN;
    dbus.Init.Mode = UART_MODE_RX;
    dbus.Init.OverSampling = UART_OVERSAMPLING_16;
    dbus.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&dbus) != HAL_OK)
        Error_Handler();
    dma_rx.Instance = DMA1_Stream1;
    dma_rx.Init.Request = DMA_REQUEST_UART5_RX;
    dma_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    dma_rx.Init.MemInc = DMA_MINC_ENABLE;
    dma_rx.Init.Mode = DMA_NORMAL;
    dma_rx.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&dma_rx) != HAL_OK)
        Error_Handler();
    __HAL_LINKDMA(&dbus, hdmarx, dma_rx);
    HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    start_rx();
}
static void bus_init(FDCAN_HandleTypeDef *h, unsigned bus)
{
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = (bus == 1 || SHOOT_ENABLE) ? 0x201 : CAN2_YAW_FEEDBACK;
    filter.FilterID2 = bus == 1 ? 0x208 : CAN2_PITCH_FEEDBACK;
    if (HAL_FDCAN_ConfigFilter(h, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(h, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(h) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(
            h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF, 0) !=
            HAL_OK)
        Error_Handler();
}
void robot_io_init(void)
{
    if ((uintptr_t)rx < 0x24000000u || (uintptr_t)rx + sizeof(rx) > 0x24050000u ||
        (SCB->CCR & SCB_CCR_DC_Msk) != 0u)
        Error_Handler();
    input.cold_start = (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != RESET);
    __HAL_RCC_CLEAR_RESET_FLAGS();
    dbus_init();
    bus_init(&hfdcan1, 1);
    bus_init(&hfdcan2, 2);
}
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *h, uint32_t flags)
{
    (void)h;
    if (flags & FDCAN_IT_BUS_OFF)
        input.io_fault = 1;
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t flags)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t data[64];
    unsigned bus = h == &hfdcan1 ? 1 : 2;
    if (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
    {
        robot_debug.rx_lost++;
        input.io_fault = 1;
    }
    while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0))
    {
        uint32_t now = HAL_GetTick();
        int i;
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK)
        {
            input.io_fault = 1;
            break;
        }
        if (hdr.RxFrameType != FDCAN_DATA_FRAME || hdr.IdType != FDCAN_STANDARD_ID ||
            hdr.DataLength != FDCAN_DLC_BYTES_8 || hdr.FDFormat != FDCAN_CLASSIC_CAN)
        {
            robot_debug.bad_frames++;
            continue;
        }
        if (SHOOT_ENABLE && bus == 2 && hdr.Identifier >= 0x201 && hdr.Identifier <= 0x203)
        {
            if (motor_decode(&input.shoot_motor[hdr.Identifier - 0x201], data, now))
                robot_debug.can_rx[1]++;
            else
                robot_debug.bad_frames++;
            continue;
        }
        i = motor_index(bus, hdr.Identifier);
        if (i < 0)
            continue; /* CAN2: skip unassigned IDs 0x204 and 0x206. */
        if (!input.motor[i].seen || now - input.motor[i].tick > MOTOR_TIMEOUT_MS)
            input.motor[i].online_since = now;
        if (input.motor[i].seen)
        {
            uint32_t gap = now - input.motor[i].tick;
            if (gap > robot_debug.gap_ms[i])
                robot_debug.gap_ms[i] = gap;
            if (LIFT_ENABLE && (i == LIFT_L || i == LIFT_R) && gap >= MOTOR_TIMEOUT_MS)
            {
                input.lift_gap_count++;
                input.io_fault = 1;
            }
        }
#if STANDARD_CHASSIS
        if (bus == 1)
            input.io_fault = 0;
#endif
        if (motor_decode(&input.motor[i], data, now))
        {
            motor_measure_t *m = &input.motor[i];
            int32_t step = ecd_delta(m->ecd, m->last_ecd);
            if (LIFT_ENABLE && (i == LIFT_L || i == LIFT_R) &&
                (step > LIFT_MAX_ECD_STEP || step < -LIFT_MAX_ECD_STEP))
            {
                input.lift_gap_count++;
                input.io_fault = 1;
            }
            robot_debug.can_rx[bus - 1]++;
        }
        else
            robot_debug.bad_frames++;
    }
}
void robot_snapshot(feedback_t *f)
{
    taskENTER_CRITICAL();
    if (restart_rx && dbus.RxState == HAL_UART_STATE_READY)
        start_rx();
    *f = input;
    f->now = HAL_GetTick();
    INS_feedback(f);
    taskEXIT_CRITICAL();
}
static void send(FDCAN_HandleTypeDef *h, uint32_t id, const int16_t *cmd)
{
    uint8_t data[8] = {0};
    FDCAN_TxHeaderTypeDef hdr = {0};
    if (ROBOT_OUTPUT_ENABLE)
    {
        hdr.Identifier = id;
        hdr.IdType = FDCAN_STANDARD_ID;
        hdr.TxFrameType = FDCAN_DATA_FRAME;
        hdr.DataLength = FDCAN_DLC_BYTES_8;
        hdr.FDFormat = FDCAN_CLASSIC_CAN;
        taskENTER_CRITICAL();
#if STANDARD_CHASSIS
        if (input.rc_valid && HAL_GetTick() - input.rc_tick <= DBUS_TIMEOUT_MS)
#else
        if (input.rc_valid && input.rc.rc.s[0] != RC_SW_DOWN && !input.io_fault &&
            (!WHEEL_BENCH || (input.rc.rc.s[0] == RC_SW_MID && input.rc.rc.s[1] != RC_SW_UP)) &&
            HAL_GetTick() - input.rc_tick < DBUS_TIMEOUT_MS)
#endif
            pack_motor_cmd(data, cmd);
        taskEXIT_CRITICAL();
        if (HAL_FDCAN_GetTxFifoFreeLevel(h) == 0 || HAL_FDCAN_AddMessageToTxFifoQ(h, &hdr, data) != HAL_OK)
        {
            robot_debug.tx_errors++;
            input.io_fault = 1;
        }
        else
            robot_debug.can_tx[h == &hfdcan1 ? 0 : 1]++;
    }
}
void CAN_cmd_chassis(const int16_t cmd[8])
{
    if (WHEEL_ENABLE)
        send(&hfdcan1, 0x200, cmd);
    if (TRACK_ENABLE || LIFT_ENABLE)
        send(&hfdcan1, 0x1FF, cmd + 4);
}
void CAN_cmd_shoot(const int16_t cmd[4])
{
#if SHOOT_ENABLE
    send(&hfdcan2, 0x200, cmd);
#else
    (void)cmd;
#endif
}
void CAN_cmd_gimbal(const int16_t cmd[2])
{
    int16_t slots[4] = {0};
    slots[CAN2_YAW_ID - 1u] = cmd[0];
    slots[CAN2_PITCH_ID - 1u] = cmd[1];
    if (GIMBAL_ENABLE)
        send(&hfdcan2, 0x1FF, slots);
}
