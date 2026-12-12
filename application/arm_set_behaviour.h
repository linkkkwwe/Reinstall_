#ifndef ARM_SET_BEHAVIOUR_H
#define ARM_SET_BEHAVIOUR_H
#include "pid.h"
#include "main.h"
#include "struct_typedef.h"
#include "DMMotor.h"
#include "DJIMotor.h"
#include "remote_control.h"
#include "arm_control.h"
//#include "arm_task.h"

//RM电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
//机械臂初始化回中值，允许的误差,并且在误差范围内停止一段时间以及最大时间6s后解除初始化状态，
#define ARM_INIT_ANGLE_ERROR 0.05f
#define ARM_INIT_STOP_TIME 100
#define ARM_INIT_TIME 6000
#define MOTOR_DISTANCE_TO_CENTER 0.3f

////电机编码值转化成角度值
//#ifndef MOTOR_ECD_TO_RAD
//#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192


#define INIT_JOINT1_SET 0.0f
#define INIT_JOINT2_SET 0.0f
#define INIT_JOINT3_SET 0.0f
#define INIT_JOINT4_SET 0.0f


//使用遥控器控制时对遥控器通道值输入进行×一个比例系数
#define Joint1_RC_SEN  -0.0000060f
#define Joint2_RC_SEN  -0.0000054f //0.005
#define Joint3_RC_SEN  -0.0000060f //0.005
#define Joint4_RC_SEN  -0.0000060f //J4 腕回转，方向反了就把负号去掉

#define  ARM_NOFORCE_CHANNEL 0

  
#define CUSTOM_ANGLE_NOISE_THRESHOLD 0.0087f  // ≈0.5°
//#define YAW_MOUSE_SEN   0.00005f
//#define PITCH_MOUSE_SEN 0.00015f

//#define YAW_ENCODE_SEN    0.01f
//#define PITCH_ENCODE_SEN  0.01f



#define Joint1_CHANNEL 2   //左手上下 -> J1 腰回转
#define Joint2_CHANNEL 1   //右手前后 -> J2 大臂
#define Joint3_CHANNEL 0   //右手左右 -> J3 小臂
#define Joint4_CHANNEL 3   //左手左右 -> J4 腕回转

#define ARM_INIT_STOP_TIME       100


//遥控器输入死区，因为遥控器存在差异，摇杆在中间，其值不一定为零 根据具体情况调试
#define RC_DEADBAND   10
#define RC_joint1_channel_DEADBAND   50
typedef enum
{
    ARM_MOTOR_RAW = 0, //电机原始值控制
	  ARM_MOTOR_INIT,
    ARM_MOTOR_ENCONDE, //电机编码值角度控制
	  ARM_MOTOR_CONTROL,
} Arm_motor_mode_e;


// //电机编码值转化成角度值
// #ifndef RMMotor_Ecd_to_Rad
// #define RMMotor_Ecd_to_Rad 0.000766990394f // 2*  PI  /8192
// #endif

typedef enum
{
    ARM_ZERO_FORCE = 0,    // 机械臂无力
    ARM_INIT_ANGLE,        // 机械臂初始值模式（下档→中档触发）
    ARM_RELATIVE_ANGLE,    // 遥控器累加模式（上档）
    ARM_CUSTOM_ANGLE       // 控制器角度模式（上档→中档触发）
} arm_behaviour_e;     
extern arm_behaviour_e arm_behaviour;

typedef enum
{
  ARM_JIAZHUAN_OPEN =0,
  ARM_JIAZHUAN_CLOSE,
}arm_jiazhuan_STA;

typedef enum
{
    JIAZHUA_CLOSE = 0,  // 关闭
    JIAZHUA_OPEN  = 1,  // 打开
    JIAZHUA_INIT  = 2   // 初始化
} Jiazhua_State_e;

bool_t CUP_State(void);
typedef struct
{
  fp32 joint1;
	fp32 joint2;
	fp32 joint3;
	fp32 joint4;
} Arm_Joint;

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;
    fp32 get;
    fp32 err;

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;
} arm_PID_t;


typedef struct
{
    const DMMotor_measure_t *arm_motor_measure;     //DM电机结构体
    Arm_motor_mode_e arm_motor_mode;           //机械臂电机控制状态机
    Arm_motor_mode_e last_arm_motor_mode;
	  Jiazhua_State_e  arm_sta;
	

   
    fp32 offset_rad;     //  电机零点偏移量  单位rad
    fp32 max_relative_angle; //rad
    fp32 min_relative_angle; //rad
    fp32 relative_angle;     //rad关节角度
    fp32 relative_angle_set; //rad
    fp32 motor_gyro;         //rad/s
    fp32 motor_gyro_set;  
    fp32 current_set;
    fp32 raw_cmd_current;
    fp32 given_current;
    fp32 max_vel;
} DM_Motor_t;//达妙电机结构体



typedef struct
{
 const RC_ctrl_t *Arm_rc_ctrl;
 const ARM_ctrl_t *arm_ctrl;
 DM_Motor_t   arm_motor;
 DM_Motor_t   arm_j1_motor;
 DM_Motor_t   arm_j2_motor;
 DM_Motor_t   arm_j3_motor;
 DM_Motor_t   arm_j4_motor;
 DM_Motor_t   arm_jiazhua_motor;

} arm_control_t;//机械臂接收结构体


static void Arm_no_force(fp32 *j1,fp32 *j2,fp32 *j3,fp32 *j4);
static void Arm_init_control(fp32 *j1,fp32 *j2,fp32 *j3,fp32 *j4, arm_control_t *arm_control_set);
static void Arm_relative_control(fp32 *j1,fp32 *j2,fp32 *j3,fp32 *j4,arm_control_t *arm_control_set);
void Arm_behaviour_control_set(fp32 *j1,fp32 *j2,fp32 *j3,fp32 *j4,arm_control_t *arm_behaviour_set_control);			
void Arm_behaviour_set(arm_control_t *arm_set_struct);
void Arm_behaviour_mode_set(arm_control_t *arm_set_mode);


#endif



