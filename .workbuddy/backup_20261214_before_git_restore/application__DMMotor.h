#ifndef DMMOTOR_H
#define DMMOTOR_H
#include "main.h"
#define DMMotor_CAN hcan1

#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPEED_MODE	  0x200

typedef struct {
    float P_MIN;
    float P_MAX;
    float V_MIN;
    float V_MAX;
    float KP_MIN;
    float KP_MAX;
    float KD_MIN;
    float KD_MAX;
    float T_MIN;
    float T_MAX;
} DMMotor_Params_t;



// 2. 声明参数表（外部定义，内部实现）
extern const DMMotor_Params_t dmmotor_params_table[];

// 控制ID（发送给电机的ID）
#define DM4310_ID        CAN_joint1_MOTOR_ID    // 4310电机（关节1）
#define DM10010_ID       CAN_joint2_MOTOR_ID    // 10010电机（关节2）
#define DM8009_ID        CAN_joint3_MOTOR_ID    // 8009电机（关节3）
#define DM6220_ID        CAN_joint4_MOTOR_ID    // 6220电机（关节4）
#define DMJIAZHUAN_ID    CAN_jiazhua_MOTOR_ID   // 夹爪电机（4310）






//根据上面模仿大疆电机获取数据
//达妙电机数据获取
//ptr 放入电机 rx_message放入接收数据的data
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

typedef enum
{
  CAN_joint1_MOTOR_ID = 0x01,//腰
	CAN_joint2_MOTOR_ID = 0x02,//肩
	CAN_joint3_MOTOR_ID = 0x03,//肘
	CAN_joint4_MOTOR_ID = 0x04,//腕
  CAN_jiazhua_MOTOR_ID = 0x05,//夹爪

} DM_can_msg_id_e;

		
typedef struct 
{
    uint8_t id;             // 控制器id
    uint8_t err;            // 故障类型  0失能 1使能 8超压 9欠压 A过流 等等还有B C D E情况
    uint16_t pos_int;    
    uint16_t vel_int;
    uint16_t tor_int;
    float pos;              // 位置信息
    float vel;              // 速度信息
    float tor;              // 扭矩信息
    float T_Mos;            // MOS管上的温度信息
    float T_Rotor;          // 电机线圈的温度信息
    uint32_t rx_ms;  // CAN 帧到达时间
} DMMotor_measure_t;

/* J3 调试状态。mailbox_count 只计入 HAL 接受的 MIT 帧。 */
typedef struct
{
    uint32_t feedback_count;
    uint32_t poll_requests;
    uint32_t last_feedback_ms;
    uint32_t queued_count;
    uint32_t queue_full_count;
    uint32_t mailbox_count;
    uint16_t last_mailbox_pos_raw;
    uint8_t status;
    uint8_t latched_fault;
} DMM_J3_Diagnostics;

extern volatile DMM_J3_Diagnostics g_dm_j3_diag;
void DMM_J3_LatchFault(uint8_t status);
void DMM_J3_RecordFeedback(uint8_t status);
uint8_t DMM_J3_FeedbackReady(void);
uint8_t DMM_J3_AllowTx(const uint8_t *data, uint8_t len);
void DMM_J3_RecordMailbox(const uint8_t data[8]);

void DMM_pos_ctrl(uint16_t motor_id, float pos, float vel);
void DMM_mit_ctrl( uint16_t motor_id, float pos, float vel,float kp, float kd, float tor);
void DMM_save_pos_zero( uint16_t motor_id, uint16_t mode_id);
void DMM_disable_motor_mode(uint16_t motor_id, uint16_t mode_id);
void DMM_enable_motor_mode(uint16_t motor_id, uint16_t mode_id);

#endif

///**
//************************************************************************
//* @brief:      	dm4310_fbdata: 获取DM4310电机反馈数据函数
//* @param[in]:   motor:    指向motor_t结构的指针，包含电机相关信息和反馈数据
//* @param[in]:   rx_data:  指向包含反馈数据的数组指针（需确保长度≥8字节，对应8个反馈字段）
//* @retval:     	void
//* @details:    	从接收到的8字节原始数据中提取DM4310电机的反馈信息，包括：
//*               1. 电机ID（区分多电机）、运行状态（正常/故障等）
//*               2. 位置/速度/扭矩（原始整数→实际物理量转换）
//*               3. MOS管温度、线圈温度（直接读取温度值）
//*               注：物理量转换依赖motor->tmp中的极限值（PMAX/VMAX/TMAX），单位需结合电机手册确认
//************************************************************************
//**/
//void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
//{
//	// 1. 解析电机ID：取rx_data[0]的低4位（&0x0F屏蔽高4位）
//	// 作用：多电机系统中唯一标识当前电机（如1号电机、2号电机）
//	motor->para.id = (rx_data[0]) & 0x0F;

//	// 2. 解析电机状态：取rx_data[0]的高4位（>>4右移4位，丢弃低4位）
//	// 作用：表示电机当前运行模式/故障状态（如0x00=待机、0x01=运行、0x0F=过温故障，需参考DM4310手册）
//	motor->para.state = (rx_data[0]) >> 4;

//	// 3. 解析位置原始整数（p_int）：rx_data[1]是高位字节，rx_data[2]是低位字节
//	// 逻辑：rx_data[1]左移8位（占高8位），与rx_data[2]（低8位）拼接成16位整数
//	motor->para.p_int = (rx_data[1] << 8) | rx_data[2];

//	// 4. 解析速度原始整数（v_int）：rx_data[3]是高位字节，rx_data[4]的高4位是低位
//	// 逻辑：rx_data[3]左移4位（占高12位中的高8位），rx_data[4]右移4位（占高12位中的低4位）
//	motor->para.v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);

//	// 5. 解析扭矩原始整数（t_int）：rx_data[4]的低4位是高位，rx_data[5]是低位
//	// 逻辑：先通过&0x0F屏蔽rx_data[4]的高4位，再左移8位（占高12位），与rx_data[5]（低8位）拼接
//	motor->para.t_int = ((rx_data[4] & 0x0F) << 8) | rx_data[5];

//	// 6. 位置原始整数→实际物理量（pos）：调用uint_to_float进行线性转换
//	// 转换规则：将16位p_int映射到[-PMAX, PMAX]区间（示例PMAX=12.5，单位通常为rad/度，需看手册）
//	motor->para.pos = uint_to_float(motor->para.p_int, -motor->tmp.PMAX, motor->tmp.PMAX, 16); // (-12.5,12.5)

//	// 7. 速度原始整数→实际物理量（vel）：调用uint_to_float进行线性转换
//	// 转换规则：将12位v_int映射到[-VMAX, VMAX]区间（示例VMAX=45.0，单位通常为rad/s/deg/s）
//	motor->para.vel = uint_to_float(motor->para.v_int, -motor->tmp.VMAX, motor->tmp.VMAX, 12); // (-45.0,45.0)

//	// 8. 扭矩原始整数→实际物理量（tor）：调用uint_to_float进行线性转换
//	// 转换规则：将12位t_int映射到[-TMAX, TMAX]区间（示例TMAX=18.0，单位通常为Nm）
//	motor->para.tor = uint_to_float(motor->para.t_int, -motor->tmp.TMAX, motor->tmp.TMAX, 12); // (-18.0,18.0)

//	// 9. 解析MOS管温度（Tmos）：rx_data[6]直接表示温度值（8位无符号数，单位℃，范围0~255℃）
//	// 作用：监测电机驱动模块（MOS管）温度，防止过温损坏
//	motor->para.Tmos = (float)(rx_data[6]);

//	// 10. 解析线圈温度（Tcoil）：rx_data[7]直接表示温度值（8位无符号数，单位℃，范围0~255℃）
//	// 作用：监测电机定子线圈温度，避免线圈过热烧毁
//	motor->para.Tcoil = (float)(rx_data[7]);
//}
