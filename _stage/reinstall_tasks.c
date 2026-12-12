/**
 * @file reinstall_tasks.c
 * @brief ��ģ���� FreeRTOS �������񣨾�̬ջ����ռ configTOTAL_HEAP_SIZE����
 *
 * �ṹ����Ӣ�۹��� app_tasks.c��
 *   - ÿ������ģ��һ�����񣬼���ģ��ֻ���� reinstall_tasks_create() ���һ�Ρ�
 *   - ջȫ����̬���䣨FreeRTOS heap ֻ�� 15KB����̬ osThreadNew ��ʧ�ܣ���
 *   - ���ȼ��������ţ�can_rx(Realtime) > defaultTask(Realtime-1) >
 *     arm(Realtime-2) > head/yaw(High) > feed(Normal+1) > joint(Normal)��
 *
 * ҵ���߼����ڸ�ģ��ԭ�е� xxx_step() ����ļ�ֻ����ʲôʱ�������
 */
#include "reinstall_tasks.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include "Arm_task.h"       /* arm_task_step()   */
#include "arm_set_behaviour.h" /* Arm_behaviour_mode_set() */
#include "feed_control.h"   /* feed_control_step() */
#include "head_control.h"   /* head_control_step() */
#include "jiazhua_State.h"  /* jiazhua_step()    */
#include "reinstall_app.h"  /* g_reinstall_fault_mask / FAULT_BIT_* */
#include "reinstall_config.h"
#include "yaw_control.h"    /* yaw_control_step() */

/* ---------------- ���ڣ�ms������ԭ���й�����������һ�� ----------------
 * ע�⣺ȫ���� _TASK_ ǰ׺������� yaw_config.h / feed_config.h
 * ���ģ���ڲ����ٺ꣨YAW_PERIOD_MS / FEED_PERIOD_MS���ض����ͻ�� */
#define ARM_TASK_PERIOD_MS      2U
#define JOINT_TASK_PERIOD_MS   10U
#define YAW_TASK_PERIOD_MS      5U
#define HEAD_TASK_PERIOD_MS     5U
#define FEED_TASK_PERIOD_MS     5U

/* ---------------- ��̬ջ����λ��Word��1 Word = 4 Byte�� ---------------- */
#define ARM_STACK_WORDS   1024U   /* 4KB��ԭ���� arm_task ���� 1024 */
#define JOINT_STACK_WORDS  256U   /* 1KB��ԭ���� joint_task ����  256 */
#define YAW_STACK_WORDS    512U   /* 2KB */
#define HEAD_STACK_WORDS   512U   /* 2KB */
#define FEED_STACK_WORDS   512U   /* 2KB */

static StackType_t  arm_stack[ARM_STACK_WORDS];
static StaticTask_t arm_cb;
static StackType_t  joint_stack[JOINT_STACK_WORDS];
static StaticTask_t joint_cb;
static StackType_t  yaw_stack[YAW_STACK_WORDS];
static StaticTask_t yaw_cb;
static StackType_t  head_stack[HEAD_STACK_WORDS];
static StaticTask_t head_cb;
static StackType_t  feed_stack[FEED_STACK_WORDS];
static StaticTask_t feed_cb;

static osThreadId_t arm_handle;
static osThreadId_t joint_handle;
static osThreadId_t yaw_handle;
static osThreadId_t head_handle;
static osThreadId_t feed_handle;

/* ==================== ������� ==================== */

/* ��е���Ĺؽڣ�ԭ���� arm_task��2ms */
static void arm_task_entry(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        /* arm_control �ɱ������ռ����ѭ��ֻд arm_behaviour ȫ��ö�� */
        Arm_behaviour_mode_set(&arm_control);
        arm_task_step();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(ARM_TASK_PERIOD_MS));
    }
}

/* ��צ��ԭ���� joint_task��10ms */
static void joint_task_entry(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        jiazhua_step();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(JOINT_TASK_PERIOD_MS));
    }
}

/* Yaw��2ms */
static void yaw_task_entry(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        if (yaw_control_step(osKernelGetTickCount()))
            g_reinstall_fault_mask &= ~FAULT_BIT_YAW;
        else
            g_reinstall_fault_mask |= FAULT_BIT_YAW;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(YAW_TASK_PERIOD_MS));
    }
}

/* ͷ�� Pitch + Ħ���֣�2ms */
static void head_task_entry(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        if (head_control_step(osKernelGetTickCount()))
            g_reinstall_fault_mask &= ~FAULT_BIT_HEAD;
        else
            g_reinstall_fault_mask |= FAULT_BIT_HEAD;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(HEAD_TASK_PERIOD_MS));
    }
}

/* �����̣�5ms */
static void feed_task_entry(void *argument)
{
    TickType_t last = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        if (feed_control_step(osKernelGetTickCount()))
            g_reinstall_fault_mask &= ~FAULT_BIT_FEED;
        else
            g_reinstall_fault_mask |= FAULT_BIT_FEED;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(FEED_TASK_PERIOD_MS));
    }
}

/* ==================== ���� ==================== */

bool reinstall_tasks_create(void)
{
    if (REINSTALL_ARM_COMMISSIONED)
    {
        const osThreadAttr_t arm_attr = {
            .name = "arm_task",
            .cb_mem = &arm_cb,   .cb_size = sizeof(arm_cb),
            .stack_mem = arm_stack, .stack_size = sizeof(arm_stack),
            .priority = (osPriority_t)((int)osPriorityRealtime - 2),
        };
        const osThreadAttr_t joint_attr = {
            .name = "joint_task",
            .cb_mem = &joint_cb,  .cb_size = sizeof(joint_cb),
            .stack_mem = joint_stack, .stack_size = sizeof(joint_stack),
            .priority = osPriorityNormal,
        };
        arm_handle = osThreadNew(arm_task_entry, NULL, &arm_attr);
        if (arm_handle == NULL) return false;
        joint_handle = osThreadNew(joint_task_entry, NULL, &joint_attr);
        if (joint_handle == NULL) return false;
    }

    if (REINSTALL_GIMBAL_COMMISSIONED)
    {
        const osThreadAttr_t yaw_attr = {
            .name = "yaw_task",
            .cb_mem = &yaw_cb,    .cb_size = sizeof(yaw_cb),
            .stack_mem = yaw_stack, .stack_size = sizeof(yaw_stack),
            .priority = osPriorityHigh,
        };
        yaw_handle = osThreadNew(yaw_task_entry, NULL, &yaw_attr);
        if (yaw_handle == NULL) return false;
    }

    if (REINSTALL_HEAD_COMMISSIONED)
    {
        const osThreadAttr_t head_attr = {
            .name = "head_task",
            .cb_mem = &head_cb,   .cb_size = sizeof(head_cb),
            .stack_mem = head_stack, .stack_size = sizeof(head_stack),
            .priority = osPriorityHigh,
        };
        head_handle = osThreadNew(head_task_entry, NULL, &head_attr);
        if (head_handle == NULL) return false;
    }

    if (REINSTALL_SHOOTER_COMMISSIONED)
    {
        const osThreadAttr_t feed_attr = {
            .name = "feed_task",
            .cb_mem = &feed_cb,   .cb_size = sizeof(feed_cb),
            .stack_mem = feed_stack, .stack_size = sizeof(feed_stack),
            .priority = (osPriority_t)((int)osPriorityNormal + 1),
        };
        feed_handle = osThreadNew(feed_task_entry, NULL, &feed_attr);
        if (feed_handle == NULL) return false;
    }

    return true;
}
