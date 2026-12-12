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
void can_process_task(void const *pvParameters);

#endif

