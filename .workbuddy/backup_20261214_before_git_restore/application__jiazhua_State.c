#include "jiazhua_State.h"
#include "remote_control.h"
#include "arm_set_behaviour.h"
#include "arm_control.h"

extern arm_control_t arm_control;

uint8_t gripper_state = JIAZHUA_INIT;
volatile fp32 open_angle = -0.82f, close_angle = -1.77f, init_angle = -1.93f;

/* 夹爪机械行程（实测）：全闭 -1.93 ~ 全开 -0.82，目标超出就截断，防止填错值顶死限位 */
#define GRIPPER_MIN_ANGLE   (-1.93f)     /* 实测全闭 */
#define GRIPPER_MAX_ANGLE   (-0.82f)     /* 实测全开 */

/* 当前仅接 J2/J3/J4，保留原任务入口，禁止夹爪自动使能。 */
#define ARM_GRIPPER_CONNECTED 0
#if !ARM_GRIPPER_CONNECTED
void joint_task(void const *pvParameters)
{
    (void)pvParameters;
    for (;;) vTaskSuspend(NULL);
}
#else
static void jiazhua_choose(volatile fp32 *add_angle);

void joint_task(void const *pvParameters)
{
    vTaskDelay(500);
    DMM_enable_motor_mode(CAN_jiazhua_MOTOR_ID, MIT_MODE);
    volatile fp32 control_angle = 0.0f;

    while(1)
    {
        jiazhua_choose(&control_angle);

        /* 目标限幅：夹爪行程 [全闭, 全开]，超出截断 */
        if (control_angle < GRIPPER_MIN_ANGLE)       control_angle = GRIPPER_MIN_ANGLE;
        else if (control_angle > GRIPPER_MAX_ANGLE)  control_angle = GRIPPER_MAX_ANGLE;
        DMM_mit_ctrl(CAN_jiazhua_MOTOR_ID, control_angle, 0, JIAZHUA_DM4310_KP, JIAZHUA_DM4310_KD, 0);
        vTaskDelay(10);
    }
}

static void jiazhua_choose(volatile fp32 *add_angle)
{
    if (!add_angle) return;
    if (arm_control.Arm_rc_ctrl == NULL) return;

    // 自定义控制器模式：夹爪由控制器上的按键控制
    //   F1 端 Key_task() 是个自锁按键，值 0/1 放在帧内 JIAzhuan_state 字段里。
    //   这里做"变化沿"判断：按键状态每翻转一次，夹爪就在 开/合 之间切换一次，
    //   这样上电状态不确定、按键按住不放都不会出错。
    if (arm_behaviour == ARM_CUSTOM_ANGLE && arm_control.arm_ctrl != NULL)
    {
        static uint16_t last_ctrl_key = 0;
        static uint8_t  ctrl_key_init  = 0;
        uint16_t ctrl_key = arm_control.arm_ctrl->joint_data.JIAzhuan_state;

        if (!ctrl_key_init)
        {
            last_ctrl_key = ctrl_key;
            ctrl_key_init = 1;
        }
        else if (ctrl_key != last_ctrl_key)
        {
            last_ctrl_key = ctrl_key;
            gripper_state = (gripper_state == JIAZHUA_OPEN) ? JIAZHUA_CLOSE : JIAZHUA_OPEN;
        }
    }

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
#endif
