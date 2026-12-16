#ifndef JUDGE_TASK_H
#define JUDGE_TASK_H

#include "stdint.h"
#include "FreeRTOS.h"
#include "queue.h"

// 队列消息结构
typedef struct {
    uint8_t source;               // 数据源标识（保留）
    uint16_t joint1_ecd;
    uint16_t joint2_ecd;
    uint16_t joint3_ecd;
    uint16_t joint4_ecd;
    uint16_t JIAzhuan_state;
    uint16_t arm_reset;
} Judge_ControlMsg_t;

// 任务配置
#define JUDGE_QUEUE_SIZE        10
#define JUDGE_TASK_STACK_SIZE   512
#define JUDGE_TASK_PRIORITY     2

// 函数声明
void Judge_Task_Init(void);
BaseType_t Judge_Send_ControlMsg(Judge_ControlMsg_t *msg);
void Judge_Task(void *pvParameters);
#endif


