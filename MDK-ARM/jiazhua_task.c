#include "jiazhua_task.h"
#include "remote_control.h"
#include "arm_control.h"
#include "cmsis_os.h"
#include "arm_set_behaviour.h"
extern arm_control_t arm_control;
// 夹爪当前状态（全局，方便其他模块访问）
uint8_t gripper_state = JIAZHUA_CLOSE;

void joint_task(void const *pvParameters)
{
   
    vTaskDelay(50);  
   
    DMM_enable_motor_mode(CAN_jiazhua_MOTOR_ID, MIT_MODE);
    vTaskDelay(10);  // 等待模式切换生效

    // 2. 夹爪控制主循环
    while(1)
    {
        
        if(arm_control.Arm_rc_ctrl != NULL)
        {
            
            if(switch_is_up(arm_control.Arm_rc_ctrl->rc.s[1]))
            {
                gripper_state = JIAZHUA_OPEN;
            }
          
            else if(switch_is_mid(arm_control.Arm_rc_ctrl->rc.s[1]))
            {
                gripper_state = JIAZHUA_CLOSE;
            }
          
        }

      
        if(gripper_state == JIAZHUA_OPEN)
        {
           
            DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, 5, 0, JIAZHUA_DM4310_KP, JIAZHUA_DM4310_KD, 0);
        }
        else if(gripper_state == JIAZHUA_CLOSE)
        {
           
            DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, -3, 0, JIAZHUA_DM4310_KP, JIAZHUA_DM4310_KD, 0);
        }

        
        vTaskDelay(5);
    }
}