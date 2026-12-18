#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "arm_set_behaviour.h"
#include "struct_typedef.h"
//RM电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096

const DMMotor_measure_t *get_DM_joint1_motor_measure_point(void);
const DMMotor_measure_t *get_DM_joint2_motor_measure_point(void);
const DMMotor_measure_t *get_DM_joint3_motor_measure_point(void);
const DMMotor_measure_t *get_DM_joint4_motor_measure_point(void);
const DMMotor_measure_t *get_DM_jiazhuan_motor_measure_point(void);
const motor_measure_t *get_DJI_joint5_motor_measure_point(void);
const motor_measure_t *get_DJI_joint6_motor_measure_point(void);
extern const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);

typedef enum
{
  CAN_joint1_REC_ID = 0x11,//腰
	CAN_joint2_REC_ID = 0x12,//肩
	CAN_joint3_REC_ID = 0x13,//肘
  CAN_joint4_REC_ID = 0x14,//腕
	CAN_jiazhuan_REC_ID = 0x15,//夹爪
} DM_REC_msg_id_e;
/* Watch 展开 arm_can_diag.j4 / grip。pos 不变时用计数和帧龄判断反馈是否持续。 */
typedef struct
{
    uint32_t feedback_count;   // 标准帧 ID、长度及电机号均符合，且已完成位置解码
    uint32_t age_ms;           // 距最近有效帧的时间，未收到时为 0xFFFFFFFF
    uint32_t mailbox_count;    // 该电机命令装入发送邮箱的次数，不等于电机已应答
    uint32_t poll_count;       // 发起只读反馈查询的次数
    uint32_t poll_mailbox;     // 只读请求已提交 HAL 邮箱
    uint32_t other_count;      // 可疑帧次数，other_id 为 0 也可能是有效 CAN ID
    uint32_t bad_count;        // 反馈 ID 正确但长度或电机号不符
    uint32_t last_feedback_ms;
    uint16_t other_id;         // 低 4 位相符但反馈 ID 不同的最近一个可疑帧，仅供查线
    uint8_t status;            // 最近一次有效帧的状态高 4 位
} arm_dm_diag_t;

typedef struct
{
    arm_dm_diag_t j4;
    arm_dm_diag_t grip;
    uint32_t rx_count;         // CAN1 进入接收回调的标准数据帧
    uint32_t rx_drop;          // CAN1 软件接收队列满
    uint32_t tx_drop;          // CAN1 软件发送队列满
    uint32_t tx_error;         // HAL 邮箱提交失败
    uint32_t esr;              // CAN1 当前错误状态寄存器
} arm_can_diag_t;

extern volatile arm_can_diag_t arm_can_diag;
void can_process_task(void const *pvParameters);

#endif

