#ifndef __CAN_BUFFER_H
#define __CAN_BUFFER_H

#include "stm32f4xx_hal.h"
#include "stdint.h"
#include "string.h"


#define CAN_TX_BUF_SIZE 128  // 发送缓冲区大小
#define CAN_RX_BUF_SIZE 64  // 接收缓冲区大小


typedef struct {
    uint32_t rx_time_ms;       /* HAL tick captured on reception. */
    uint32_t std_id;            // 标准ID
    uint8_t data[8];            // 数据域
    uint8_t len;                // 数据长度（0~8）
} CAN_Frame_t;

/* 环形队列结构体 */
typedef struct {
    CAN_Frame_t buf[CAN_TX_BUF_SIZE];  // 缓冲区数组
    uint16_t head;                     // 头指针（取数据）
    uint16_t tail;                     // 尾指针（存数据）
    uint16_t count;                    // 当前有效数据个数
} CAN_RingBuf_t;

/* 全局缓冲区声明 */
extern CAN_RingBuf_t can1_tx_buf;  // CAN1发送缓冲区
extern CAN_RingBuf_t can2_tx_buf;  // CAN2发送缓冲区
extern CAN_RingBuf_t can1_rx_buf;  // CAN1接收缓冲区
extern CAN_RingBuf_t can2_rx_buf;  // CAN2接收缓冲区

/************************** 缓冲区基础操作函数 **************************/
/**
 * @brief  初始化环形队列
 * @param  buf: 队列指针
 * @retval 无
 */
void CAN_RingBuf_Init(CAN_RingBuf_t *buf);

/**
 * @brief  向环形队列写入数据（非阻塞，满则返回失败）
 * @param  buf: 队列指针
 * @param  frame: CAN帧数据
 * @retval 0=成功，1=队列满
 */
uint8_t CAN_RingBuf_Write(CAN_RingBuf_t *buf, const CAN_Frame_t *frame);

/**
 * @brief  从环形队列读取数据（非阻塞，空则返回失败）
 * @param  buf: 队列指针
 * @param  frame: 存储读取数据的指针
 * @retval 0=成功，1=队列空
 */
uint8_t CAN_RingBuf_Read(CAN_RingBuf_t *buf, CAN_Frame_t *frame);

/**
 * @brief  清空环形队列
 * @param  buf: 队列指针
 * @retval 无
 */
void CAN_RingBuf_Clear(CAN_RingBuf_t *buf);

/************************** CAN发送/接收封装函数 **************************/
/**
 * @brief  CAN发送数据（先入队，不直接发送）
 * @param  hcan: CAN句柄
 * @param  std_id: 标准ID
 * @param  data: 发送数据
 * @param  len: 数据长度
 * @retval 0=成功入队，1=队列满
 */
uint8_t CAN_Send_Enqueue(CAN_HandleTypeDef *hcan, uint32_t std_id, const uint8_t *data, uint8_t len);

/**
 * @brief  轮询发送CAN缓冲区中的数据（任务中调用）
 * @param  hcan: CAN句柄
 * @param  tx_buf: 对应CAN的发送缓冲区
 * @retval 发送的帧数
 */
uint8_t CAN_TxBuf_Process(CAN_HandleTypeDef *hcan, CAN_RingBuf_t *tx_buf);

/**
 * @brief  处理CAN接收缓冲区的数据（任务中调用，解析电机数据）
 * @retval 处理的帧数
 */
uint8_t CAN_RxBuf_Process(void);
uint32_t CAN_GetArmGravityFeedbackTime(uint16_t motor_id);

#endif /* __CAN_BUFFER_H */

