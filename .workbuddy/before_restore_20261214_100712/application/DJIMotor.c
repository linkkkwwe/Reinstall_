#include "DJIMotor.h"
#include "bsp_can.h"
#include "can_buffer.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;


////声明电机变量
//static motor_measure_t DJI_joint4,DJI_joint5, DJI_joint6;//j4 6020 j5 2006 j6 2006
//static DMMotor_measure_t DMMotor_joint1,DMMotor_joint2,DMMotor_joint3;//j1 4310 j2 10010 j3 8009
/*
motor data,  0:chassis motor1 3508;1:chassis motor3 3508;2:chassis motor3 3508;3:chassis motor4 3508;
4:yaw gimbal motor 6020;5:pitch gimbal motor 6020;6:trigger motor 2006;
电机数据, 0:底盘电机1 3508电机,  1:底盘电机2 3508电机,2:底盘电机3 3508电机,3:底盘电机4 3508电机;
4.joint4 6020电机; 5:joint5 2006电机; 6:joint6 2006电机*/


static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];

/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
uint8_t CAN_TryChassisCurrent(const int16_t current[4], uint32_t *mailbox)
{
    uint8_t i;
    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 8U;
    for (i = 0U; i < 4U; i++)
    {
        uint16_t value = (uint16_t)current[i];
        chassis_can_send_data[2U * i] = (uint8_t)(value >> 8);
        chassis_can_send_data[2U * i + 1U] = (uint8_t)value;
    }
#if CHASSIS_USE_CAN1
    return CAN1_TryChassisTx(&chassis_tx_message, chassis_can_send_data, mailbox);
#else
    return HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message,
                               chassis_can_send_data, mailbox) == HAL_OK;
#endif
}

/* 在同一总线查邮箱 ID，旧轮帧已完成后不能误取消复用该邮箱的机械臂帧。 */
uint8_t CAN_ChassisJogPending(uint32_t mailbox)
{
    uint8_t slot;
    uint32_t tir;
    if (mailbox != CAN_TX_MAILBOX0 && mailbox != CAN_TX_MAILBOX1 &&
        mailbox != CAN_TX_MAILBOX2) return 0U;
    slot = mailbox == CAN_TX_MAILBOX0 ? 0U : (mailbox == CAN_TX_MAILBOX1 ? 1U : 2U);
    tir = CHASSIS_CAN.Instance->sTxMailBox[slot].TIR;
    return (tir & (CAN_TI0R_STID | CAN_TI0R_IDE | CAN_TI0R_RTR)) ==
           ((uint32_t)CAN_CHASSIS_ALL_ID << CAN_TI0R_STID_Pos) &&
           HAL_CAN_IsTxMessagePending(&CHASSIS_CAN, mailbox);
}

uint8_t CAN_CancelChassisJog(uint32_t mailbox)
{
    uint32_t primask = __get_PRIMASK();
    uint8_t ok;
    __disable_irq();
    ok = !CAN_ChassisJogPending(mailbox) ||
         HAL_CAN_AbortTxRequest(&CHASSIS_CAN, mailbox) == HAL_OK;
    __set_PRIMASK(primask);
    return ok;
}

void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    const int16_t current[4] = {motor1, motor2, motor3, motor4};
    uint32_t mailbox;
    (void)CAN_TryChassisCurrent(current, &mailbox);
}

/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      joint5: (0x205) 2006电机控制电流, 范围 [-30000,30000]
  * @param[in]      joint6: (0x206) 2006电机控制电流, 范围 [-10000,10000]
  * @param[in]      rev: (0x208) 保留，电机控制电流
  * @retval         none
  */
void CAN_cmd_j456(int16_t joint5, int16_t joint6, int16_t rev,int16_t rev1)
{
    uint32_t send_mail_box;
    gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
    gimbal_tx_message.IDE = CAN_ID_STD;
    gimbal_tx_message.RTR = CAN_RTR_DATA;
    gimbal_tx_message.DLC = 0x08;
    gimbal_can_send_data[0] = (joint5 >> 8);
    gimbal_can_send_data[1] = joint5;
    gimbal_can_send_data[2] = (joint6 >> 8);
    gimbal_can_send_data[3] = joint6;
    gimbal_can_send_data[4] = (rev1 >> 8);
    gimbal_can_send_data[5] = rev1;
    gimbal_can_send_data[6] = (rev >> 8);
    gimbal_can_send_data[7] = rev;
    HAL_CAN_AddTxMessage(&GIMBAL_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}



