#include "judge_task.h"
#include "refree_judge.h"
#include "arm_control.h"          // 包含 ARM_ctrl_t 定义
#include "bsp_arm_refree.h"
#include "string.h"
#include "cmsis_os.h"
#include "remote_control.h"
extern ARM_ctrl_t arm_ctrl;       // 引用全局机械臂控制变量

TaskHandle_t xJudgeTaskHandle = NULL;
//static uint32_t judge_msg_count = 0;
// 声明外部队列（来自 remote_control.c）
extern QueueHandle_t xJudgeFrameQueue;

/**
  * @brief 裁判系统任务初始化
  */
void Judge_Task_Init(void)
{
    // 不再创建队列，直接创建任务
    xTaskCreate(Judge_Task,
                "Judge_Task",
                JUDGE_TASK_STACK_SIZE,
                NULL,
                JUDGE_TASK_PRIORITY,
                &xJudgeTaskHandle);
}


/**
  * @brief 裁判系统主任务（100Hz）
  */
void Judge_Task(void *pvParameters)
{
    judge_frame_msg_t msg;
    const TickType_t xMaxBlockTime = pdMS_TO_TICKS(10); // 最大阻塞10ms

    for (;;)
    {
        // 处理从USART1队列接收的裁判系统帧
        while (xQueueReceive(xJudgeFrameQueue, &msg, 0) == pdTRUE)
        {
            judge_parse_frame(msg.data, msg.len);
        }
        // 处理原有USART6裁判系统数据
        judge_update();

        // 等待新帧通知或超时
        ulTaskNotifyTake(pdTRUE, xMaxBlockTime);
    }
}

