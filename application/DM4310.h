#ifndef DM4310_H
#define DM4310_H
#include "main.h"
//达妙电机的can通道
#define DM_CAN hcan1


//达妙电机的模式设置
#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPEED_MODE	    	0x200

//达妙电机的PID参数

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

//达妙电机数据获取
#define get_DMMotor_measure(ptr, rx_message)                                                       \
    {                                                                                              \
        (ptr)->id = (uint8_t)((rx_message)[0] & 0x0f);                                       \
        (ptr)->err = (uint8_t)((rx_message)[0] >> 4);                                      \
        (ptr)->pos_int = (uint16_t)((rx_message)[1] << 8 | (rx_message)[2]);           \
        (ptr)->vel_int = (uint16_t)((rx_message)[3] << 4 | (rx_message)[4] >> 4);      \
        (ptr)->tor_int = (uint16_t)(((rx_message)[4] & 0x0f) << 8 | (rx_message)[5]);  \
        (ptr)->T_Mos = (float)((rx_message)[6]);                                             \
        (ptr)->T_Rotor = (float)((rx_message)[7]);                                           \
    }
		
		
		
typedef struct 
{
    uint8_t id;             // 控制器id
    uint8_t err;            // 故障类型  0失能 1使能 8超压 9欠压 A过流 等等还有B C D E情况
    uint16_t pos_int;    //位置式
    uint16_t vel_int;     //速度式控制
    uint16_t tor_int;   //力矩控制
    float pos;              // 位置信息
    float vel;              // 速度信息
    float tor;              // 扭矩信息
    float T_Mos;            // MOS管上的温度信息
    float T_Rotor;          // 电机线圈的温度信息
} DMMotor_measure_t;

void dm_all_motor_enable(hcan_t* hcan, motor_t *motor);
void dm_all_motor_disable(hcan_t* hcan, motor_t *motor);


#endif
