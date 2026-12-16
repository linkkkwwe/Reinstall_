#ifndef ARM_TASK_H
#define ARM_TASK_H
#include "arm_set_behaviour.h"
#include "CAN_receive.h"

/* 主手 1/2/3 分别对应实臂 J3/J2/J4。预留主手 4 为腰轴，当前未接。
 * 0 只用 J2~J4；装好并标定腰轴后改为 1 可恢复 J1~J4。
 * 所有关节仍按原编号存储，掩码最低位对应 J1。任务与 CAN 共用同一配置。 */
#ifndef ARM_USE_WAIST
#define ARM_USE_WAIST  0
#endif
#if ARM_USE_WAIST == 0
#define ARM_FIRST_AXIS_INDEX  1U
#define ARM_JOINT_MASK        0x0EU
#elif ARM_USE_WAIST == 1
#define ARM_FIRST_AXIS_INDEX  0U
#define ARM_JOINT_MASK        0x0FU
#else
#error Invalid ARM_USE_WAIST
#endif

/* 主手独立模式。1 为主手给定角度，夹爪关闭，授权入口见下方；
 * 0 恢复遥控器拨杆授权和原夹爪按键。切换须重新编译，不在运行中自动切换。 */
#ifndef ARM_MASTER_ONLY
#define ARM_MASTER_ONLY  1
#endif
#if ARM_MASTER_ONLY != 0 && ARM_MASTER_ONLY != 1
#error Invalid ARM_MASTER_ONLY
#endif
#define ARM_MASTER_KEY_GAP_MS    160U  // 两次按键至少相隔 160ms，防止触点连跳

/* 三轴主手、PB12 未接时的短时跟随测试。置 0 恢复 PB12 三次授权。
 * 时间由运行中的主控计时，调试暂停或主控卡死时不能代替硬件停机。 */
#ifndef ARM_KEIL_FOLLOW
#define ARM_KEIL_FOLLOW    1
#endif
#if ARM_KEIL_FOLLOW != 0 && ARM_KEIL_FOLLOW != 1
#error Invalid ARM_KEIL_FOLLOW
#endif
#define ARM_KEIL_ACTIVE     (ARM_KEIL_FOLLOW && ARM_MASTER_ONLY && !ARM_USE_WAIST)
#define ARM_EDGE_RANGE_RAD   0.10f

/* 调度和联锁参数。时间均为 ms，角度均为输出轴 rad。
 * 以下是软件调试初值，未验证机械承载、制动距离和负载。 */
#define ARM_CONTROL_TIME_MS        2U
#define ARM_LOOP_TIMEOUT_MS       10U
#define ARM_POLL_MS               20U
#define ARM_IDLE_FEEDBACK_MS     120U
#define ARM_FREEZE_FEEDBACK_MS    40U
#define ARM_ENABLE_TIMEOUT_MS    100U
#define ARM_READY_TIME_MS        300U
#define ARM_READY_WINDOW_MS     1500U
#define ARM_CONFIRM_MS           100U
#define ARM_GAIN_RAMP_MS         300U
#define ARM_STALL_MS             180U
#define ARM_HAND_FRAMES            5U
#define ARM_ALIGN_RAD             0.025f  // 启动时主手与实臂最大偏差
#define ARM_MARGIN_RAD            0.04f   // 在原有标定范围内再留余量
#define ARM_HAND_JUMP_RAD         0.05f   // 单帧主手变化
#define ARM_HAND_LEAD_RAD         0.12f   // 不追积压的远端目标
#define ARM_TRACK_ERROR_RAD       0.08f
#if ARM_KEIL_ACTIVE
#define ARM_TARGET_STEP           0.0002f // 调试目标每 2ms 最多 0.0002 rad
#else
#define ARM_TARGET_STEP           0.001f  // 每满 2ms 最多走一步，不补发
#endif
#define ARM_STILL_RAD_S           0.10f
#define ARM_MAX_RAD_S             0.80f
#define ARM_TEMP_LIMIT_C         55.0f
#define ARM_TORQUE_LIMIT_NM       2.0f
#define ARM_STALL_TORQUE_NM       0.4f

/* 实臂反馈相对于标定零点的方向，0 表示取负。主手方向另见 arm_set_behaviour.c。 */
#define JOINT1_TURN  1
#define JOINT2_TURN  1
#define JOINT3_TURN  0
#define JOINT4_TURN  1
#define JOINT1_MAX_RAD   PI
#define JOINT1_MIN_RAD  (-PI)
#define JOINT2_MAX_RAD  (-0.010000f)
#define JOINT2_MIN_RAD  (-3.53015f)
#define JOINT3_MAX_RAD    4.59675f
#define JOINT3_MIN_RAD    0.010000f
/* J4 的零点增加了 0.18806744 rad，限位相应减去，保留旧电机位置范围。 */
#define JOINT4_MAX_RAD   (2.0f * PI - 0.18806744f)
#define JOINT4_MIN_RAD  (-2.0f * PI - 0.18806744f)

typedef enum
{
    ARM_LOCKED = 0,     // 失能，只读反馈
    ARM_READY,          // 准备条件已满足，仍未发送使能
    ARM_ENABLING,       // 单次使能，等所选轴逐一确认
    ARM_HOLD,           // 首帧取实测位置，原地逐渐建立刚度
    ARM_TRACK,          // 绝对角跟随
    ARM_FAULT           // 停机锁定，不自动重试
} arm_state_e;

typedef enum
{
    ARM_OK = 0,
    ARM_WAIT_SWITCH, ARM_RC_LOST, ARM_HAND_LOST, ARM_HAND_JUMP,
    ARM_FEEDBACK_LOST, ARM_MOTOR_ERROR, ARM_ANGLE_LIMIT, ARM_NOT_ALIGNED,
    ARM_OVERSPEED, ARM_OVERHEAT, ARM_OVERTORQUE, ARM_TRACK_ERROR,
    ARM_STALL, ARM_ENABLE_TIMEOUT, ARM_CAN_ERROR, ARM_LOOP_TIMEOUT,
    ARM_GRIPPER_ERROR, ARM_KEIL_REQUIRED, ARM_KEIL_RANGE
} arm_reason_e;

typedef struct
{
#if ARM_KEIL_ACTIVE
    uint32_t keil_cmd;     // 唯一写入口，0 停止，1 启动
    uint32_t keil_stage;   // 只读，0 未就绪，1 等启动，2 启动检查，3 本次已授权
    uint8_t edge_mask;    // 本次只准退出端点的轴，第 1 位 J2、第 2 位 J3
    uint32_t left_ms;      // 保留原 Watch 布局，固定为 0，不参与控制
#endif
    arm_state_e state;
    arm_reason_e reason;   // 未就绪原因或首次停机原因
    uint8_t joint;         // 1~4 关节，5 夹爪，0 公共条件
    uint8_t motor_status;   // 电机状态或首个 CAN 反馈异常码
    uint8_t can_fault;      // 发送层锁止原因，0 正常
    uint8_t joint_mask;     // 0x0E 只用 J2/J3/J4，0x0F 使用四轴
    uint8_t hand_streak;
    uint8_t master_presses; // 临时模式已识别的 PB12 按键次数
    uint8_t gripper_on;
    uint32_t stop_ms;
    fp32 gap[4];           // 主手绝对角减实臂相对角，仅供观察
} arm_diag_t;

extern volatile arm_diag_t arm_diag;
extern arm_control_t arm_control;
extern void arm_task(void const *pvParameters);
#endif
