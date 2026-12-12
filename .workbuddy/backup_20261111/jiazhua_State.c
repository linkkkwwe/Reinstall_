#include "jiazhua_State.h"
#include "remote_control.h"
#include "arm_set_behaviour.h"
#include "arm_control.h"

extern arm_control_t arm_control;

uint8_t gripper_state = JIAZHUA_INIT;
volatile fp32 open_angle = -8.0f, close_angle = 3.0f, init_angle = 0.0f;

static void jiazhua_choose(volatile fp32 *add_angle);

void joint_task(void const *pvParameters)
{
    vTaskDelay(500);
    DMM_enable_motor_mode(CAN_jiazhua_MOTOR_ID, MIT_MODE);
    volatile fp32 control_angle = 0.0f;

    while(1)
    {
        jiazhua_choose(&control_angle);
        DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, control_angle, 0, JIAZHUA_DM4310_KP, JIAZHUA_DM4310_KD, 0);
        vTaskDelay(10);
    }
}

static void jiazhua_choose(volatile fp32 *add_angle)
{
    if (!add_angle) return;
    if (arm_control.Arm_rc_ctrl == NULL) return;

    uint16_t key = arm_control.Arm_rc_ctrl->key.v;

    if (key & KEY_PRESSED_OFFSET_C||arm_control.Arm_rc_ctrl->custom_r)//按下左键停止
        gripper_state = JIAZHUA_OPEN;
    else if (key & KEY_PRESSED_OFFSET_F||arm_control.Arm_rc_ctrl->custom_l)
        gripper_state = JIAZHUA_CLOSE;
    else if (key & KEY_PRESSED_OFFSET_B)
        gripper_state = JIAZHUA_INIT;

    if (gripper_state == JIAZHUA_OPEN)
        *add_angle = open_angle;
    else if (gripper_state == JIAZHUA_CLOSE)
        *add_angle = close_angle;
    else
        *add_angle = init_angle;
		  if(arm_control.arm_jiazhua_motor.arm_motor_measure->err==0)//防止机器人掉电达妙电机失能，重新使能
    {
        DMM_enable_motor_mode(CAN_jiazhua_MOTOR_ID,MIT_MODE);
        //printf("CAN_DM_J2_enable\n");
    }	 
}

