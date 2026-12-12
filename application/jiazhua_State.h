#ifndef JIAZHUA_STATE_H
#define JIAZHUA_STATE_H

// 必要的头文件包含（保证编译不报错）
#include "cmsis_os.h"
#include "stdint.h"
#include "arm_control.h"



#define JIAZHUA_DM4310_KP           2.0f
#define JIAZHUA_DM4310_KD           0.4f
#define JIAZHUA_init_DM4310_KP      2.0f
#define JIAZHUA_init_DM4310_KD      0.4f
extern uint8_t gripper_state;
void joint_task(void const *pvParameters);


#endif /* JIAZHUA_TASK_H */
