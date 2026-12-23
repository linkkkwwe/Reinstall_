#ifndef ARM_TASK_H
#define ARM_TASK_H
#include "arm_set_behaviour.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "DMMotor.h"
#include "DJIMotor.h"
#include "stdbool.h"

#define Arm_INIT_time 500
#define ARM_CONTROL_TIME_MS 1

extern ARM_ctrl_t arm_angle_set;
extern arm_control_t arm_control;	

#define MAX_ANGLE_STEP 0.0005f
#define JOINT1_TURN  1
#define JOINT2_TURN  1
#define JOINT3_TURN  0   // 取负：与实测限位[0.01,4.599]配套；改1必须同步镜像限位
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
/* J1 底座：车头方向为相对角 0，当前零点取 DMMotor_joint1.pos (rad)。
   机械行程和传动比未变时，只需更新下面的车头读数。 */
#define JOINT1_ZERO_RAD      1.38609123f    // 2026-12-18 朝车头

/* 12-17 同一轮测得的负端、正端和车头读数，仅用来计算相对角范围。
   不能用新零点减旧端点。重新标定行程时这三个值应一起更新。
   工作区从负端起算，arm_offset_init 最后在两端各内缩 0.04 rad。 */
#define JOINT1_CAL_MIN_RAD  (-6.0980773f)
#define JOINT1_CAL_MAX_RAD   10.0616083145f
#define JOINT1_CAL_ZERO_RAD (-3.58491611f)
#define ARM_J1_BELT_RATIO    2.2767f         // 电机输出轴转数 / 底座转数
#define JOINT1_TRAVEL_DEG    178.0f          // 底座两侧合计
#define JOINT1_MIN_RAD       (JOINT1_CAL_MIN_RAD - JOINT1_CAL_ZERO_RAD)
#define JOINT1_MECH_MAX_RAD  (JOINT1_CAL_MAX_RAD - JOINT1_CAL_ZERO_RAD)
#define JOINT1_WORK_MAX_RAD  (JOINT1_MIN_RAD + JOINT1_TRAVEL_DEG * (PI / 180.0f) * ARM_J1_BELT_RATIO)
#define JOINT1_MAX_RAD       ((JOINT1_WORK_MAX_RAD < JOINT1_MECH_MAX_RAD) ? JOINT1_WORK_MAX_RAD : JOINT1_MECH_MAX_RAD)

/* J2（2026-12-16）：以下两个端点是电机反馈 pos，单位 rad。
   主手第二路已在发送端扣除零点。实臂以较大 pos 端为零，向另一端运动时相对角减小。
   JOINT2_TURN = 1，反馈角 = pos - 零点，发送位置 = 目标角 + 零点。 */
#define JOINT2_POS_MAX_RAD   2.41874599f
#define JOINT2_POS_MIN_RAD  (-1.16254711f)
#define JOINT2_ZERO_RAD      JOINT2_POS_MAX_RAD
#define JOINT2_MAX_RAD       (JOINT2_POS_MAX_RAD - JOINT2_ZERO_RAD)  // 0
#define JOINT2_MIN_RAD       (JOINT2_POS_MIN_RAD - JOINT2_ZERO_RAD)  // -3.5812931

/* J3、J4 保留原标定。 */
#define JOINT3_ZERO_RAD (-0.976768494f)
#define JOINT4_ZERO_RAD (-1.70195293f)
#define JOINT3_MAX_RAD    4.627297876f  // 2026-12-16 由 pos 端点换算(正端, TURN=0 镜像)
#define JOINT3_MIN_RAD  (-0.106431961f) // 2026-12-16 由 pos 端点换算(负端)
#define JOINT4_MAX_RAD  ( 2.0f*PI - 0.18806744f)
#define JOINT4_MIN_RAD  (-2.0f*PI - 0.18806744f)
#define ARM_MARGIN_RAD   0.040f   // 软限位内缩余量
#define ARM_MARGIN_J23_RAD 0.040f   // arm_offset_init 只内缩一次，J2 零点指令停在端点内 0.04 rad
#define ARM_HAND4_ZERO   2350      // 主手第三路(joint3_ecd)对应 J4 的出厂零位计数
#define ARM_ALIGN_GAP_RAD 11.0f    // 进档前比较主手角与实臂相对角，二者均保留圈数，单位 rad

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

