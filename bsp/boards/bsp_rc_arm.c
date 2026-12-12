#include "bsp_rc_arm.h"
#include "bsp_usart.h"
#include "main.h"
// 替换为串口1的句柄（需确保在main.h或其他地方已正确声明）
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;


// 自定义控制器串口1 DMA双缓存区接收初始化
void Arm_rc_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    // 使能串口1接收的DMA传输
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);

    // 使能串口1空闲中断
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    // 临时失能串口1的DMA
    __HAL_DMA_DISABLE(&hdma_usart1_rx);

    // 确保DMA完全关闭
    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    } 

    // 配置DMA的外设地址（指向USART1的数据寄存器DR）
    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);

    // 配置第一个内存缓冲区地址
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);

    // 配置第二个内存缓冲区地址
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);

    // 配置每个缓冲区的最大数据长度
    hdma_usart1_rx.Instance->NDTR = dma_buf_num;

    // 使能DMA双缓冲区模式
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);

    // 使能DMA
    __HAL_DMA_ENABLE(&hdma_usart1_rx);
}

// 禁用串口1
void ARM_rc_unable(void)
{
    __HAL_UART_DISABLE(&huart1);
}

// 重置串口1接收功能（接收到错误帧时重新初始化）
void ARM_rc_restart(uint16_t dma_buf_num)
{
    __HAL_UART_DISABLE(&huart1);
    __HAL_DMA_DISABLE(&hdma_usart1_rx);

    hdma_usart1_rx.Instance->NDTR = dma_buf_num;

    __HAL_DMA_ENABLE(&hdma_usart1_rx);
    __HAL_UART_ENABLE(&huart1);
}
