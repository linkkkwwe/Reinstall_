#ifndef __BSP_ARM_REFREE_H
#define __BSP_ARM_REFREE_H
#include "refree_judge.h"  // 包含裁判系统头文件
#include "main.h"

#define JUDGE_RX_BUF_SIZE 200
void extract_arm_control_data(ext_custom_robot_data_t* robot_data);
void Judge_Init_DMA(void);
extern uint16_t jbus_rx_len;//接收到的字节
#endif /* __BSP_ARM_REFREE_H */


