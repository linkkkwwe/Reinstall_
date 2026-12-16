#include "UI_task.h"
#include "refree_UI.h"
#include "refree_judge.h"          // 提供 judge_sensor_info 和 referee_id
#include "chassic_behaviour.h"      // 提供 chassis_behaviour_mode
#include "Arm_task.h"             // 提供 arm_control
#include "jiazhua_State.h"           // 提供 gripper_state
#include "cmsis_os.h"
#include "string.h"

// 裁判系统全局变量（在 refree_judge.c 中定义）
extern judge_info_t judge_sensor_info;

// 静态 UI 图形句柄
static String_Data_t label_chassis, label_arm, label_gripper;
static String_Data_t value_chassis, value_arm, value_gripper;

/**
 * @brief 初始化静态 UI 元素（只执行一次）
 */
static void UI_Display_Init(void)
{
    referee_id_t *id = &judge_sensor_info.referee_id;

    // 清空图层 8（避免与其他 UI 冲突）
    UIDelete(id, UI_Data_Del_ALL, 8);

    // 绘制静态标签（中文需确保源文件编码为 GB2312）
    Char_Draw(&label_chassis, "chl", UI_Graph_ADD, 8, UI_Color_White, 20, 2, 150, 750, "底盘:");
    Char_ReFresh(id, label_chassis);

    Char_Draw(&label_arm, "arm", UI_Graph_ADD, 8, UI_Color_White, 20, 2, 150, 700, "机械臂:");
    Char_ReFresh(id, label_arm);

    Char_Draw(&label_gripper, "gri", UI_Graph_ADD, 8, UI_Color_White, 20, 2, 150, 650, "夹爪:");
    Char_ReFresh(id, label_gripper);

    // 初始化动态值（初始显示 "等待"）
    Char_Draw(&value_chassis, "chv", UI_Graph_ADD, 8, UI_Color_Green, 20, 2, 270, 750, "等待");
    Char_ReFresh(id, value_chassis);

    Char_Draw(&value_arm, "armv", UI_Graph_ADD, 8, UI_Color_Yellow, 20, 2, 270, 700, "等待");
    Char_ReFresh(id, value_arm);

    Char_Draw(&value_gripper, "grv", UI_Graph_ADD, 8, UI_Color_Cyan, 20, 2, 270, 650, "等待");
    Char_ReFresh(id, value_gripper);
}

/**
 * @brief 动态刷新 UI（根据最新状态更新）
 */
static void UI_Display_Refresh(void)
{
    referee_id_t *id = &judge_sensor_info.referee_id;

    // 1. 底盘模式转换
    char *chassis_str;
    switch (chassis_behaviour_mode) {
        case CHASSIS_ZERO_FORCE: chassis_str = "零力"; break;
        case CHASSIS_GO: chassis_str = "行驶"; break;
        case CHASSIS_jiazhua_ON: chassis_str = "行驶"; break;
        default: chassis_str = "未知"; break;
    }
    Char_Draw(&value_chassis, "chv", UI_Graph_Change, 8, UI_Color_Green, 20, 2, 270, 750, chassis_str);
    Char_ReFresh(id, value_chassis);

    // 2. 机械臂授权状态和故障源
    arm_state_e state = arm_diag.state;
    uint8_t joint = arm_diag.joint;
    char *arm_str;
    switch (state)
    {
        case ARM_LOCKED:   arm_str = "锁定"; break;
        case ARM_READY:    arm_str = "就绪"; break;
        case ARM_ENABLING: arm_str = "等应答"; break;
        case ARM_HOLD:     arm_str = "保持"; break;
        case ARM_TRACK:    arm_str = "跟随"; break;
        default:           arm_str = "停机"; break;
    }
    if (state == ARM_LOCKED || state == ARM_FAULT)
    {
        // 与 Watch 的 arm_diag.reason 一致。0 表示公共条件，5 为夹爪。
        Char_Draw(&value_arm, "armv", UI_Graph_Change, 8, UI_Color_Orange, 20, 2, 270, 700,
                  "%s J%u E%u", arm_str, (unsigned)joint, (unsigned)arm_diag.reason);
    }
    else
        Char_Draw(&value_arm, "armv", UI_Graph_Change, 8, UI_Color_Yellow, 20, 2, 270, 700, arm_str);
    Char_ReFresh(id, value_arm);

    // 3. 夹爪模式
    char *gripper_str;
    if (!arm_diag.gripper_on) gripper_str = "未授权";
    else if (gripper_state == JIAZHUA_OPEN) gripper_str = "打开";
    else if (gripper_state == JIAZHUA_CLOSE) gripper_str = "闭合";
    else if (gripper_state == JIAZHUA_INIT) gripper_str = "初始";
    else gripper_str = "未知";
    Char_Draw(&value_gripper, "grv", UI_Graph_Change, 8, UI_Color_Cyan, 20, 2, 270, 650, gripper_str);
    Char_ReFresh(id, value_gripper);
}

/**
 * @brief UI 显示任务（10Hz 刷新）
 * @param pvParameters 未使用
 */
static void UI_Display_Task(void *pvParameters)
{
    /* USART1 同时接收主手。没有有效裁判地址时，不发送任何界面数据。 */
    while (!judge_sensor_info.referee_id.Robot_ID || !judge_sensor_info.referee_id.Cilent_ID)
        osDelay(100);

    UI_Display_Init();   // 绘制静态元素

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15); // 10Hz

    for (;;) {
        UI_Display_Refresh();
			vTaskDelayUntil(&xLastWakeTime, xFrequency);

		}
}

/**
 * @brief 创建 UI 显示任务
 */

void Create_UI_Display_Task(void)
{
    xTaskCreate(UI_Display_Task, "UI_Display", 1024, NULL, 2, NULL);
}

