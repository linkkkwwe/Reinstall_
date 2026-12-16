#ifndef UI_TASK_H
#define UI_TASK_H

#include "arm_set_behaviour.h"
#include "chassic_behaviour.h"

typedef struct
{
    Arm_motor_mode_e arm_motor_mode;      // 机械臂模式
    chassic_behaviour_e chassis_mode;     // 底盘模式
    uint8_t gripper_state;                 // 夹爪状态
} Refree_UI_Need;

void Create_UI_Display_Task(void);

#endif

