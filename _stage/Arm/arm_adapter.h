/**
 * @file arm_adapter.h
 * @brief 原机械臂工程 → Reinstall 工程的适配层。
 *
 *  本文件把 Reinstall 工程的底层 API 映射到原机械臂工程使用的函数签名
 *  和宏定义上。改动集中在：
 *    1. CAN ID 映射（原工程数值型 ID → Reinstall DM_ARM_JX 索引）
 *    2. DMM_enable_motor_mode / DMM_disable_motor_mode 参数数量对齐
 *       （原工程传 id + mode，Reinstall 只传 id）
 *    3. 电机反馈 getter（返回 g_dm_feedback[] 数组元素地址）
 *    4. 遥控器 RC_ctrl_t 改为编译占位符，实际字段直接读 g_dbus_remote
 *
 *  设计原则：原工程 Arm_task.c / arm_set_behaviour.c / jiazhua_State.c /
 *  arm_control.c 的业务控制逻辑一行不变。遥控器字段访问点（约 15 处）
 *  需要把 Arm_rc_ctrl->xxx 替换成 g_dbus_remote.xxx，详见各业务文件注释。
 */

#ifndef ARM_ADAPTER_H
#define ARM_ADAPTER_H

#include "main.h"            /* HAL_GetTick() */
#include "DMMotor.h"         /* g_dm_feedback[]、DMM_mit_ctrl() 等 */
#include "robot_config.h"    /* DM_ARM_J1 ... DM_ARM_GRIPPER 索引 */
#include "dbus_remote.h"     /* g_dbus_remote 全局遥控器变量 */
#include <stdbool.h>
#include <stdint.h>

/* ============================================================
 * 1. 基础类型别名
 * ============================================================ */

/** 原工程用 fp32 浮点类型，Reinstall 直接用 C 标准 float。 */
typedef float fp32;

/** 原工程用 bool_t 布尔类型，Reinstall 用 C 标准 bool。 */
#ifndef __bool_true_false_are_defined
typedef unsigned char bool_t;
#endif

/* ============================================================
 * 2. FreeRTOS 临界区 → HAL 中断关开
 * ============================================================ */

/** 原工程在 arm_init() / arm_task_mode_switch() 里用 FreeRTOS 临界区保护。 */
#define taskENTER_CRITICAL()  __disable_irq()
#define taskEXIT_CRITICAL()   __enable_irq()

/* ============================================================
 * 3. DMM 电机 API 参数对齐
 * ============================================================ */

/** 原工程 enable 帧模式 ID 常量（达妙 MIT 模式固定为 1）。 */
#define MIT_MODE 1U

/**
 *  @brief 原工程传 (motor_id, mode) 两参数，Reinstall 只需要 motor_id。
 *  @note Reinstall 的 DMM_enable_motor_mode() 内部固定使用 MIT 模式，
 *        所以原工程传进来的 mode 参数被宏直接丢掉。
 */
#define DMM_enable_motor_mode(motor_id, mode)  DMM_enable_motor_mode((motor_id))
#define DMM_disable_motor_mode(motor_id, mode) DMM_disable_motor_mode((motor_id))

/* ============================================================
 * 4. CAN ID → Reinstall 电机索引映射
 * ============================================================ */

/**
 *  @brief 原工程 Arm_task.h 里定义的 CAN_jointX_MOTOR_ID 是电机在总线上的
 *         命令 ID（0x01 / 0x02 ...）。Reinstall 的 DMM_mit_ctrl / DMM_enable_
 *         motor_mode 接收的是 DM_ARM_JX 数组索引（0 / 1 / 2 / 3 / 4）。
 *         两者数值上差 1，这里做映射。
 */
#define CAN_joint1_MOTOR_ID  DM_ARM_J1      /* 0x01 → 0 */
#define CAN_joint2_MOTOR_ID  DM_ARM_J2      /* 0x02 → 1 */
#define CAN_joint3_MOTOR_ID  DM_ARM_J3      /* 0x03 → 2 */
#define CAN_joint4_MOTOR_ID  DM_ARM_J4      /* 0x04 → 3 */
#define CAN_jiazhua_MOTOR_ID DM_ARM_GRIPPER /* 0x05 → 4 */

/* ============================================================
 * 5. 电机反馈 getter
 * ============================================================ */

/**
 *  @brief 原工程 arm_init() 里通过这些 getter 把电机反馈指针挂到
 *         DM_Motor_t::arm_motor_measure 字段上。Reinstall 的反馈统一存
 *         在全局数组 g_dm_feedback[DM_MOTOR_COUNT] 里，直接返回数组元素
 *         地址即可。
 */

static inline const DMMotor_measure_t *get_DM_joint1_motor_measure_point(void)
{
    return &g_dm_feedback[DM_ARM_J1];
}
static inline const DMMotor_measure_t *get_DM_joint2_motor_measure_point(void)
{
    return &g_dm_feedback[DM_ARM_J2];
}
static inline const DMMotor_measure_t *get_DM_joint3_motor_measure_point(void)
{
    return &g_dm_feedback[DM_ARM_J3];
}
static inline const DMMotor_measure_t *get_DM_joint4_motor_measure_point(void)
{
    return &g_dm_feedback[DM_ARM_J4];
}
static inline const DMMotor_measure_t *get_DM_jiazhua_motor_measure_point(void)
{
    return &g_dm_feedback[DM_ARM_GRIPPER];
}

/* ============================================================
 * 6. 遥控器占位结构体
 * ============================================================ */

/**
 *  @brief arm_set_behaviour.h 里 arm_behaviour_control_set 结构体包含
 *         RC_ctrl_t *Arm_rc_ctrl 指针字段。Reinstall 遥控器字段直接读
 *         g_dbus_remote，不需要通过指针间接访问。这里只保留结构体定义
 *         让编译通过，get_remote_control_point() 返回一个静态 dummy 指针
 *         绕过业务代码里的空指针检查，业务代码里的字段访问统一改成直接
 *         读 g_dbus_remote.keyboard / switch_left / channel[i] 等。
 */
typedef struct {
    struct { uint16_t v; } key;           /* 占位，实际用 g_dbus_remote.keyboard */
    struct {
        int16_t ch[5];
        uint8_t s[2];
    } rc;                                 /* 占位，实际用 g_dbus_remote */
    uint8_t custom_l;
    uint8_t custom_r;
} RC_ctrl_t;

/** 让空指针检查通过的 dummy 结构体（所有字段 0）。 */
static RC_ctrl_t g_arm_rc_dummy = {0};

/** 返回非 NULL 指针，满足业务代码里的 Arm_rc_ctrl == NULL 检查。 */
static inline RC_ctrl_t *get_remote_control_point(void)
{
    return &g_arm_rc_dummy;
}

/* ============================================================
 * 7. 原工程 rc_deadband_limit 辅助函数
 * ============================================================ */

/**
 *  @brief 原工程 arm_set_behaviour.c 里调用 rc_deadband_limit() 过滤遥控
 *         器通道死区。这里直接用宏实现，避免额外依赖。
 */
static inline int16_t rc_deadband_limit(
    int16_t raw_value, int16_t out, int16_t deadband)
{
    if ((raw_value > -deadband) && (raw_value < deadband))
    {
        return 0;
    }
    return raw_value;
}

#endif /* ARM_ADAPTER_H */
