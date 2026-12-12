#ifndef BSP_RC_H
#define BSP_RC_H

#include <stdint.h>

/**
 * @brief 初始化遥控器接收（DMA双缓冲 + 空闲中断）
 * @param rx1_buf     缓冲区0地址
 * @param rx2_buf     缓冲区1地址
 * @param dma_buf_num 每个缓冲区大小（字节）
 */
void RC_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);

/**
 * @brief 初始化 DBUS(DR16/DT7) 接收，走 USART3 + DMA 双缓冲 + 空闲中断
 * @param rx1_buf     缓冲区0地址
 * @param rx2_buf     缓冲区1地址
 * @param dma_buf_num 每个缓冲区大小（字节），DBUS 建议 36
 */
void RC_init_dbus(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);

/**
 * @brief 禁用遥控器接收（关闭串口）
 */
void RC_unable(void);

/**
 * @brief 重启DMA接收（用于异常恢复）
 * @param dma_buf_num 缓冲区大小
 */
void RC_restart(uint16_t dma_buf_num);

#endif

