#ifndef ARM_CONTROL_H  // 修正拼写错误
#define ARM_CONTROL_H  // 修正拼写错误

#include "struct_typedef.h"

#define ARM_FRAME_TOTAL_LENGTH 39  // 整包长度（39字节）
#define ARM_RX_BUF_NUM 40          // DMA接收缓冲区大小（>39，避免溢出）
#define CONTROLLER_CMD_ID 0x0302   // 与F1一致的命令码，用于校验


#define ARM_FRAME_HEADER_LEN 5     // 帧头长度（5字节）
#define ARM_FRAME_DATA_LEN 30      // 数据段长度（30字节，与F1 CONTR_DATA_LENGTH一致）
#define ARM_FRAME_CRC16_LEN 2      // CRC16帧尾长度

typedef __packed struct  // __packed：紧凑结构体，取消内存对齐（避免SBUS帧解析时字节错位）
{
//自定义控制器内容				
				 __packed struct
        {      
                uint16_t joint1_ecd;
                uint16_t joint2_ecd;
                uint16_t joint3_ecd;
                uint16_t joint4_ecd;
                uint16_t JIAzhuan_state;
  					    uint16_t arm_reset;
        } joint_data;//机械臂各关节的角度data。

} ARM_ctrl_t;  // 总结构体：包含遥控器、鼠标、键盘的所有控制数据




//获取遥控器返回指针；
const ARM_ctrl_t *get_arm_control_point(void);
extern void arm_control_init(void); 

/**
  * @brief          自定义控制器帧解析入口（供 USART1 空闲中断调用）
  * @param[in]      buf: 接收到的原始帧
  * @param[in]      len: 帧长度
  * @retval         none
  */
void arm_frame_parse(volatile const uint8_t *buf, uint16_t len);
#define ARM_CTRL_TIMEOUT_MS  500U   /* 超过 500ms 没收到帧才算离线(2026-12-16 放宽，避免偶发丢帧误触发离线 latch) */
uint8_t arm_ctrl_is_online(void);
/* 高 24 位为链路代次，低字节为 PB13 电平标记，单次 32 位读取。 */
extern volatile uint32_t hand_load_sample;
/* 原帧 data[14..29] = 标记、序号、14字节文本。只改运行参数，不写 Flash。 */
extern volatile uint8_t vofa_mail[16];
extern volatile uint8_t vofa_link;
extern volatile float vofa_gravity_scale, vofa_head_kg, vofa_grip_nm;

#endif
