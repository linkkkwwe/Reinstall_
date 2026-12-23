#include "bsp_tx_UI.h"
#include "main.h"
#include "arm_control.h"

extern UART_HandleTypeDef huart1;   // 裁判系统使用的串口句柄
static volatile uint8_t tx_dma_busy = 0;   // DMA发送忙标志

// DMA发送完成回调（由HAL库在中断中自动调用）
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) {
        tx_dma_busy = 0;
    }
}

// 裁判系统发送函数（供refree_UI.c调用）
void RefereeSend(uint8_t *data, uint16_t len)
{
    // 如果前一次发送未完成，直接丢弃本次发送（或可根据需求选择等待或返回）
    if ((vofa_link && arm_ctrl_is_online()) || tx_dma_busy) {
        // 可以根据需要增加错误计数或直接返回
        return;
    }
    tx_dma_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart1, data, len) != HAL_OK) tx_dma_busy = 0;
}