#ifndef DJIMOTOR_H
#define DJIMOTOR_H

#include "struct_typedef.h"


/* 底盘默认用 CAN2。台架临时共用 CAN1 时可改为 1。 */
#ifndef CHASSIS_USE_CAN1
#define CHASSIS_USE_CAN1 0
#endif
#if CHASSIS_USE_CAN1 == 1
#define CHASSIS_CAN hcan1
#elif CHASSIS_USE_CAN1 == 0
#define CHASSIS_CAN hcan2
#else
#error Invalid CHASSIS_USE_CAN1
#endif
#define GIMBAL_CAN hcan2
//读取RM电机数据包括底盘电机与M2006电机
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,//3508
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,

    CAN_joint5_MOTOR_ID = 0x205,//2006
    CAN_joint6_MOTOR_ID = 0x206,//2006
    CAN_GIMBAL_ALL_ID = 0x1FF,

} DJI_can_msg_id_e;


typedef struct
{
     uint16_t ecd;           //转子机械角度
    int16_t speed_rpm;      //转子转速
    int16_t given_current;  //实际转矩电流
    uint8_t temperate;      //电机温度
    int16_t last_ecd;       //上次转子机械角度
    int16_t ecd_count;      //转子数
} motor_measure_t;

uint8_t CAN_TryChassisCurrent(const int16_t current[4], uint32_t *mailbox);
uint8_t CAN_ChassisJogPending(uint32_t mailbox);
uint8_t CAN_CancelChassisJog(uint32_t mailbox);
void CAN_cmd_j456(int16_t joint5, int16_t joint6, int16_t rev,int16_t rev1);
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);		
#endif
