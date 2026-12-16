#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
/* Shared by the arm task and the CAN transmit guard. */
#define ARM_ENABLE_FEEDBACK_MS  80U
#define ARM_RUN_FEEDBACK_MS     50U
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
/* 下标 0~4 依次对应 J1~J4、夹爪。arrival_ms 为接收中断时间。 */
typedef struct
{
    DMMotor_measure_t motor;
    uint32_t arrival_ms;
    uint32_t count;           // 为 0 表示还没有有效反馈
    uint8_t fault;            // 首次异常锁存：电机状态码，或 0xF0 协议错误、0xF1 接收队列满
} ArmCanFeedback_t;

uint8_t CAN_ChassisGetFeedback(uint8_t wheel, int16_t *rpm, uint8_t *temp, uint32_t max_age_ms);
void CAN_ArmReadFeedback(ArmCanFeedback_t out[5]);
/* 发送层复核用，state 为 0 失能、1 使能、其他值不限。 */
uint8_t CAN_ArmFeedbackReady(uint8_t mask, uint8_t state);
uint8_t CAN_ArmFeedbackInvalidMask(uint8_t mask, uint8_t state);
void can_process_task(void const *pvParameters);

#endif

