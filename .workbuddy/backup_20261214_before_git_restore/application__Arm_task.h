#ifndef ARM_TASK_H
#define ARM_TASK_H
#include "arm_set_behaviour.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "DMMotor.h"
#include "DJIMotor.h"
#include "stdbool.h"

#define Arm_INIT_time 500
#define ARM_CONTROL_TIME_MS 2U

extern ARM_ctrl_t arm_angle_set;
extern arm_control_t arm_control;	

#define MAX_ANGLE_STEP 0.0005f
#define JOINT1_TURN  1
#define JOINT2_TURN  1
#define JOINT3_TURN  0   // J3 反向
#define JOINT4_TURN  1
#define MOTOR5_TURN  1
#define MOTOR6_TURN  1
#define JIAZHUA_TURN  1

////电机编码值转化成角度值
//#ifndef MOTOR_ECD_TO_RAD
//#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192
//#endif
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD (2.0f*PI/4096.0f) //      2.0*  PI  /4096
#endif
#define TWO_PI 2*PI
#define motor_time 600

//*自定义控制器宏定义*//
#define JOINT1_MAX_RAD 4*PI
#define JOINT1_MIN_RAD -4*PI

/* 最近实测零点，单位 rad。J2 向负方向、J3 向正方向离开零端。
 * 软件限位在标定边界内再留 0.04 rad。J4 沿用原电机绝对范围。 */
#define JOINT2_ZERO_RAD  0.304989815f
#define JOINT3_ZERO_RAD (-0.976768494f)
#define JOINT4_ZERO_RAD (-1.70195293f)
#define JOINT2_MIN_RAD  (-3.53015f)
#define JOINT2_MAX_RAD  (-0.010f)
#define JOINT3_MIN_RAD    0.010f
#define JOINT3_MAX_RAD    4.59675f
#define JOINT4_MIN_RAD  (-2.0f*PI - 0.18806744f)
#define JOINT4_MAX_RAD  ( 2.0f*PI - 0.18806744f)
#define ARM_MARGIN_RAD   0.040f
#define ARM_STEP_RAD     0.002f    // 上线/初始化过渡期每 2ms 步进（约 1 rad/s）
#define ARM_FREE_BAND_RAD  0.080f  // 目标与主手差小于此值即解除限速，正常跟随不限速
#define ARM_RAMP_MS      300U
#define ARM_HAND4_ZERO   2350      // 主手第三路对应 J4
extern volatile uint32_t arm_enable;
extern volatile uint8_t arm_ready;

#ifndef CLAMP  //判断是否超出最大值最小值，限幅
#define CLAMP(value, min, max) \
    ((value) < (min) ? (min) : ((value) > (max) ? (max) : (value)))
#endif

#define WRAP_THRESHOLD 2000    // 跨零点判断阈值（>2000判定为跨零点）
#define NOISE_THRESHOLD 10     // 噪声过滤阈值（<10视为抖动，不处理）
#define ECD_MAX 4096
#define ECD_MIN 0


// 更新后的 MultiCircleData_t 结构体
typedef struct {
    uint16_t last_ecd;
    uint16_t ecd_init;
    int32_t circle_cnt;
    fp32 total_angle;
    
    // 新增字段
    int32_t temp_circle_ecd;  // 临时圈数累积
    int32_t last_total_ecd;   // 上次总编码器值（用于滤波）
    
    // 原有的限位字段
    bool is_init;
    fp32 single_min;
    fp32 single_max;
    fp32 safe_min;
    fp32 safe_max;
} MultiCircleData_t;

// 更新初始化数组（注意现在的顺序需要完全匹配结构体）
static MultiCircleData_t joint_multi_circle[4] = {
    // Joint1：单圈-π~π 
    {
        0,                      // last_ecd
        0,                      // ecd_init
        0,                      // circle_cnt
        0.0f,                   // total_angle
        0,                      // temp_circle_ecd 
        0,                      // last_total_ecd 
        false,                  // is_init
        -PI,                    // single_min
        PI,                     // single_max
        JOINT1_MIN_RAD,         // safe_min
        JOINT1_MAX_RAD          // safe_max
    },
    // Joint2：单圈-π~0 
    {
        0,                      // last_ecd
        0,                      // ecd_init
        0,                      // circle_cnt
        0.0f,                   // total_angle
        0,                      // temp_circle_ecd
        0,                      // last_total_ecd
        false,                  // is_init
        -PI,                    // single_min
        0,                      // single_max (注意：原来为PI，根据您的需求改为0)
        JOINT2_MIN_RAD,         // safe_min
        JOINT2_MAX_RAD          // safe_max
    },
    // Joint3：单圈-π~0 
    {
        0,                      // last_ecd
        0,                      // ecd_init
        0,                      // circle_cnt
        0.0f,                   // total_angle
        0,                      // temp_circle_ecd
        0,                      // last_total_ecd
        false,                  // is_init
        -PI,                    // single_min
        0,                      // single_max (注意：原来为PI，根据您的需求改为0)
        JOINT3_MIN_RAD,         // safe_min
        JOINT3_MAX_RAD          // safe_max
    },
    // Joint4：单圈-π~π 
    {
        0,                      // last_ecd
        0,                      // ecd_init
        0,                      // circle_cnt
        0.0f,                   // total_angle
        0,                      // temp_circle_ecd
        0,                      // last_total_ecd
        false,                  // is_init
        -PI,                    // single_min
        PI,                     // single_max
        JOINT4_MIN_RAD,         // safe_min
        JOINT4_MAX_RAD          // safe_max
    }
};

typedef struct
{      
		fp32 joint1_angle;
		fp32 joint2_angle;
		fp32 joint3_angle;
		fp32 joint4_angle;
		fp32 JIAzhuan_set_angle;
			 
} Joint_angle;//机械臂各关节的角度data。

extern Joint_angle joint_angle_set;


//电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191

extern void arm_task(void const *pvParameters);

#endif

