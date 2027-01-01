#include "debug_uart.h"
#include "usart.h"
#include "cmsis_os.h"
#include "task.h"

static DMA_HandleTypeDef dma_tx;
static debug_frame_t frame __attribute__((aligned(32)));
static uint32_t sequence, dropped;

void DMA1_Stream2_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&dma_tx);
}
void debug_uart_init(void)
{
    /* DMA1 不能访问 DTCM。与 DR16 共用 DMA1 时钟，不共用 stream。 */
    if ((uintptr_t)&frame < 0x24000000u || (uintptr_t)&frame + sizeof(frame) > 0x24050000u ||
        (SCB->CCR & SCB_CCR_DC_Msk) != 0u)
        Error_Handler();
    MX_USART1_UART_Init();
    __HAL_RCC_DMA1_CLK_ENABLE();
    dma_tx.Instance = DMA1_Stream2;
    dma_tx.Init.Request = DMA_REQUEST_USART1_TX;
    dma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    dma_tx.Init.MemInc = DMA_MINC_ENABLE;
    dma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    dma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    dma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    dma_tx.Init.Mode = DMA_NORMAL;
    dma_tx.Init.Priority = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&dma_tx) != HAL_OK)
        Error_Handler();
    __HAL_LINKDMA(&huart1, hdmatx, dma_tx);
    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
}
void debug_uart_publish(const feedback_t *f, const chassis_move_t *c, const gimbal_control_t *g)
{
    uint32_t seq = sequence++;
    /* 不在发送中修改缓冲。串口繁忙时跳帧，不等待。 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        dropped++;
        return;
    }
    taskENTER_CRITICAL();
    debug_frame_fill(&frame, f, c, g, &robot_debug, seq, dropped);
    taskEXIT_CRITICAL();
    frame.crc = debug_crc(&frame);
    __DMB();
    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&frame, sizeof(frame)) != HAL_OK)
        dropped++;
}
