#include "DMMotor.h"
#include "main.h"
#include "bsp_can.h"
#include "dm_motor_drv.h"  // 包含float_to_uint/uint_to_float函数
#include "can_buffer.h"
// -------------------------- 核心：电机参数表（修正语法格式，成员名完整） --------------------------
const DMMotor_Params_t dmmotor_params_table[] = {
[DM4310_ID] = {    // 4310电机（关节1）
				.P_MIN = -12.5f, 
				.P_MAX = 12.5f,  
				.V_MIN = -30.0f,
				.V_MAX = 30.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -10.0f,
				.T_MAX = 10.0f,
		},
    [DM6220_ID] = {    // 6220电机（关节4）- 扭矩范围更大
    	  .P_MIN = -12.5f, 
				.P_MAX = 12.5f,  
				.V_MIN = -45.0f,
				.V_MAX = 45.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -10.0f,
				.T_MAX = 10.0f,
    },
    [DM8009_ID] = {    // 8009电机（关节3）- 速度范围更大
     	  .P_MIN = -12.5f, 
				.P_MAX = 12.5f,  
				.V_MIN = -45.0f,
				.V_MAX = 45.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -30.0f,
				.T_MAX = 30.0f,
    },
    [DM10010_ID] = {   // 10010电机（关节2）- 综合参数
  	    .P_MIN = -12.5f, 
				.P_MAX = 12.5f,  
				.V_MIN = -25.0f,
				.V_MAX = 25.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -50.0f,//200
				.T_MAX = 50.0f,//200
    },
    [DMJIAZHUAN_ID] = { // 夹爪电机（4310）- 扭矩更小
    	  .P_MIN = -12.5f, 
				.P_MAX = 12.5f,  
				.V_MIN = -10.0f,
				.V_MAX = 10.0f,
				.KP_MIN = 0.0f,
				.KP_MAX = 500.0f,
				.KD_MIN = 0.0f,
				.KD_MAX = 5.0f,
				.T_MIN = -2.0f,
				.T_MAX =  2.0f,
    },
};


 const DMMotor_Params_t* get_motor_params(uint8_t motor_id) {
    
       
	  // 增加参数合法性检查，避免数组越界
    if (motor_id >= sizeof(dmmotor_params_table)/sizeof(dmmotor_params_table[0])) {
        return NULL; 
    }  
      return &dmmotor_params_table[motor_id];
}

// -------------------------- 模式控制函数 --------------------------
void DMM_enable_motor_mode(uint16_t motor_id, uint16_t mode_id) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}

void DMM_disable_motor_mode(uint16_t motor_id, uint16_t mode_id) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}

void DMM_save_pos_zero(uint16_t motor_id, uint16_t mode_id) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    uint16_t id = motor_id + mode_id;
    canx_send_data(&DMMotor_CAN, id, data, 8);
}


void DMM_mit_ctrl(uint16_t motor_id, float pos, float vel, float kp, float kd, float tor) {
    uint8_t data[8];
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id + MIT_MODE;

    // 获取当前电机参数
    const DMMotor_Params_t* params = get_motor_params(motor_id);
    if (params == NULL) return;

    
    pos_tmp = float_to_uint(pos, params->P_MIN, params->P_MAX, 16);
    vel_tmp = float_to_uint(vel, params->V_MIN, params->V_MAX, 12);
    tor_tmp = float_to_uint(tor, params->T_MIN, params->T_MAX, 12);
    kp_tmp  = float_to_uint(kp,  params->KP_MIN, params->KP_MAX, 12);
    kd_tmp  = float_to_uint(kd,  params->KD_MIN, params->KD_MAX, 12);


    data[0] = (pos_tmp >> 8);
    data[1] = pos_tmp;
    data[2] = (vel_tmp >> 4);
    data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    data[4] = kp_tmp;
    data[5] = (kd_tmp >> 4);
    data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    data[7] = tor_tmp;
    
       
    canx_send_data(&hcan1, motor_id, data, 8);
}

// -------------------------- 位置速度模式函数 --------------------------
void DMM_pos_ctrl(uint16_t motor_id, float pos, float vel) {
    uint16_t id = motor_id + POS_MODE;
    uint8_t* pbuf = (uint8_t*)&pos;
    uint8_t* vbuf = (uint8_t*)&vel;
    uint8_t data[8] = {
        *pbuf, *(pbuf+1), *(pbuf+2), *(pbuf+3),
        *vbuf, *(vbuf+1), *(vbuf+2), *(vbuf+3)
    };
    canx_send_data(&DMMotor_CAN, id, data, 8);
}

