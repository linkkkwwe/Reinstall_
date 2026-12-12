#include "bsp_rc.h"
#include "main.h"

// 声明外部句柄（由HAL库自动生成，位于usart.c）
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;

/**
 * @brief 初始化遥控器DMA双缓冲接收（适配USART1）
 * @param rx1_buf     缓冲区0（例如 sbus_rx_buf[0]）
 * @param rx2_buf     缓冲区1（例如 sbus_rx_buf[1]）
 * @param dma_buf_num 缓冲区大小（建议设为36，略大于21）
 */
void RC_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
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

/**
 * @brief 初始化 DBUS(DR16/DT7) 接收（适配USART3，DMA双缓冲 + 空闲中断）
 * @param rx1_buf     缓冲区0地址
 * @param rx2_buf     缓冲区1地址
 * @param dma_buf_num 缓冲区大小（DBUS 用 36，略大于 18）
 */
void RC_init_dbus(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    // 使能串口3接收的DMA传输
    SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR);

    // 使能串口3空闲中断
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);

    // 临时失能串口3的DMA
    __HAL_DMA_DISABLE(&hdma_usart3_rx);

    // 确保DMA完全关闭
    while(hdma_usart3_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart3_rx);
    }

    // 配置DMA的外设地址（指向USART3的数据寄存器DR）
    hdma_usart3_rx.Instance->PAR = (uint32_t) & (USART3->DR);

    // 配置两个内存缓冲区地址
    hdma_usart3_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    hdma_usart3_rx.Instance->M1AR = (uint32_t)(rx2_buf);

    // 配置每个缓冲区的最大数据长度
    hdma_usart3_rx.Instance->NDTR = dma_buf_num;

    // 使能DMA双缓冲区模式
    SET_BIT(hdma_usart3_rx.Instance->CR, DMA_SxCR_DBM);

    // 使能DMA
    __HAL_DMA_ENABLE(&hdma_usart3_rx);
}

/**
 * @brief 禁用USART1（可用于异常时关闭）
 */
void RC_unable(void)
{
    __HAL_UART_DISABLE(&huart1);
}

/**
 * @brief 重启DMA接收（重新设定NDTR并启动）
 * @param dma_buf_num 缓冲区大小
 */
void RC_restart(uint16_t dma_buf_num)
{
    // 先关闭串口和DMA
    __HAL_UART_DISABLE(&huart1);
    __HAL_DMA_DISABLE(&hdma_usart1_rx);

    // 重置DMA剩余传输字节数
    hdma_usart1_rx.Instance->NDTR = dma_buf_num;

    // 重新使能DMA和串口
    __HAL_DMA_ENABLE(&hdma_usart1_rx);
    __HAL_UART_ENABLE(&huart1);
}

