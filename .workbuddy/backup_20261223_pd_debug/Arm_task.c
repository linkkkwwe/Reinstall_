#include "Arm_task.h"
#include "arm_gravity_comp.h"
#include "usart.h"
#include "Calc_CRC.h"
#include "main.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "pid.h"
#include "arm_control.h"
#include "math.h"
#include "Angle_to_Rad.h"
#include "delay.h"
#include "can_buffer.h"
#include "stdio.h"
#include "string.h" 
ARM_ctrl_t local_ctrl;  // 局部变量用于保存数据副本

static void arm_set_mode(arm_control_t *arm_set_mode_set);
static void arm_mode_change_control_transit(arm_control_t *arm_mode_change);
static fp32 motor_ecd_to_angle_change(fp32 pos, fp32 offset);
static void Arm_feedback_update(arm_control_t *feedback_update);
static void DM_joint_relative_angle_limit(DM_Motor_t *arm_motor,fp32 joint_angle);
static void arm_set_control(arm_control_t *set_control);
static void DM_joint_raw_angle_control(DM_Motor_t *arm_motor);
static void DM_joint_relative_angle_control(DM_Motor_t *arm_motor);
static void arm_control_loop(arm_control_t *control_loop);
void arm_offset_init(arm_control_t *init);
static void get_arm_control_data(arm_control_t *get_data);
static void arm_init(arm_control_t *init);



fp32 JOINT1_init_DM4310_KP = 2.0f;//1.0f;  
fp32 JOINT1_init_DM4310_KD =0.2f;//0.1f;
fp32 JOINT2_init_DM10010_KP = 5.0f;//5.f;
fp32 JOINT2_init_DM10010_KD = 1.0f;//1.0f;
fp32 JOINT3_init_DM8009_KP = 5.0f;//30
fp32 JOINT3_init_DM8009_KD = 1.0f;//3
fp32 JOINT4_init_DM6220_KP = 0.4f;
fp32 JOINT4_init_DM6220_KD = 0.2f;		


		
fp32 JOINT1_DM4310_KP = 20.0f;//原45.0f：J1换DM-J4340(峰值27Nm)，同KP饱和力矩x2.7，降刚度
fp32 JOINT1_DM4310_KD = 0.8f;//原2.0f：4340输出转速仅5.5rad/s，原KD在满速时阻尼高达11Nm
fp32 JOINT1_DM4310_TOR =0.0f;//力矩初始输出，对静态机械臂进行静态补偿
fp32 JOINT2_DM10010_KP = 20.0f;//原100.0f：J2换DM-J4310(峰值7Nm)，KP100会在0.07rad就饱和=必过温
fp32 JOINT2_DM10010_KD = 2.0f;//原5.0f：配合小电机降阻尼
fp32 JOINT2_DM10010_TOR =-0.0f;//-1.2f;
fp32 JOINT3_DM8009_KP = 15.0f;//原80.0f：J3换DM-J4310，且J3此前KP80+大误差就过温(err 0x0C)
fp32 JOINT3_DM8009_KD = 1.5f;//原4.0f
fp32 JOINT3_DM8009_TOR =0.0f;
fp32 JOINT4_DM6220_KP = 1.0f;//原0.4f：J4换DM-J4340，腕部稍提刚度
fp32 JOINT4_DM6220_KD = 0.2f;
fp32 JOINT4_DM6220_TOR = 0.0f;

//自定义控制器pd
fp32 JOINT1_CONTORL_KP = 15.0f;//J1=4310(10Nm)：腰部回转，15 足够
fp32 JOINT1_CONTORL_KD = 0.8f;//4310 阻尼
fp32 JOINT1_CONTORL_TOR =0.0f;
fp32 JOINT2_CONTORL_KP = 14.0f;//J2=4340(28Nm/V10)：同KP出力是4310的2.8倍，降到10防堵转过温
fp32 JOINT2_CONTORL_KD = 1.2f;//4340阻尼
fp32 JOINT2_CONTORL_TOR =0.0f;
fp32 JOINT3_CONTORL_KP = 11.0f;//J3=4340(28Nm/V10)：与J2同档，兼顾跟随与不过温
fp32 JOINT3_CONTORL_KD = 1.0f;//4340阻尼
fp32 JOINT3_CONTORL_TOR =0.0f;
fp32 JOINT4_CONTORL_KP = 12.0f;  
fp32 JOINT4_CONTORL_KD = 1.0f;//J4=4310 阻尼
fp32 JOINT4_CONTORL_TOR =0.0f;





//motor enconde value format, range[0-8191]
//电机编码值规整 0—8191
#define ecd_format(ecd)         \
    {                           \
        if ((ecd) > ECD_RANGE)  \
            (ecd) -= ECD_RANGE; \
        else if ((ecd) < 0)     \
            (ecd) += ECD_RANGE; \
    }	
		

//motor current 
//发送的电机电流
 fp32  j1_can_set_current = 0, j2_can_set_current = 0, j3_can_set_current = 0, j4_can_set_current=0;		
	
		//gimbal control data
//机械臂控制所有相关数据
arm_control_t arm_control;			
//Arm_Joint arm_joint_behavour_set;	 
Joint_angle joint_angle_set;		

// 每个关节的跟随状态：0=未进档(需取基准) 1=过渡期(慢速滑向旋钮位置) 2=跟随期(直接跟)
static uint8_t custom_track_state[4] = {0, 0, 0, 0};
// 离线保持标志：1=已把目标定格在断线处（防止每周期跟实际位置导致失力下垂）
static uint8_t custom_hold_latched[4] = {0, 0, 0, 0};

static fp32 custom_ramp_step[4];  // 各轴过渡期步长，每次进档或重新上线时从起步值开始

/* 只供 Keil Watch 观察，arm_follow_diag[0..3] 对应 J1..J4。
   reason 记录本周期的主手目标处理分支，不代表电机已执行。
   同一原因连续出现只计一次，切档不清零。gap 保留最近一次有效计算值。 */
typedef enum
{
    FOLLOW_OTHER_MODE = 0,  // 当前不在主手档
    FOLLOW_OFFLINE,         // 尚未收到主手帧，或已超时
    FOLLOW_J3_FEEDBACK,     // J3 反馈检查未通过
    FOLLOW_ALIGN,           // 实际进入了对齐等待分支
    FOLLOW_NO_KP,           // 电机状态为 0，控制档位置增益为 0
    FOLLOW_RAMP,            // 过渡步进
    FOLLOW_TRACK,           // 跟随步进
    FOLLOW_LIMIT_LOW,       // 本周期目标被截到下限
    FOLLOW_LIMIT_HIGH,      // 本周期目标被截到上限
    FOLLOW_J1_OUTSIDE       // J1 起点在工作区外，禁止自动拉回边缘
} arm_follow_reason_t;

typedef struct
{
    arm_follow_reason_t reason;
    uint32_t align_count;
    uint32_t offline_count;  // 含上电未收到主手帧时的首次等待
    uint32_t limit_count;
    fp32 gap;                // 主手角 - 实臂相对角，rad
    int16_t raw_ecd;         // 主手报文的有符号计数，按实臂 J1~J4 排列
    fp32 last_align_gap;     // 最近一次开始等待对齐时的差值
} arm_follow_diag_t;

volatile arm_follow_diag_t arm_follow_diag[4];

static void arm_follow_note(uint8_t idx, arm_follow_reason_t reason)
{
    volatile arm_follow_diag_t *diag = &arm_follow_diag[idx];
    if (diag->reason == reason) return;

    if (reason == FOLLOW_ALIGN)
    {
        diag->last_align_gap = diag->gap;
        ++diag->align_count;
    }
    else if (reason == FOLLOW_OFFLINE)
        ++diag->offline_count;
    else if (reason == FOLLOW_LIMIT_LOW || reason == FOLLOW_LIMIT_HIGH)
        ++diag->limit_count;

    diag->reason = reason;
}

/* 2 ms 周期。进档仍以 0.5 rad/s 起步，约 300 ms 后可达 0.8 rad/s。
   跟随期保留原目标步长，供快速操作。这里限制的是目标角变化，不代表电机实际转速。 */
#define CUSTOM_TARGET_SLEW_STEP  0.001f
#define CUSTOM_RAMP_STEP_MAX     0.0016f
#define CUSTOM_RAMP_STEP_INC     0.000004f
#define CUSTOM_TARGET_SLEW_FAST  0.05f
// 距目标小于这个值(约 3 度)就认为过渡完成，切入跟随期。
#define CUSTOM_ALIGN_BAND        0.05f

/* 按 CAN 实际收帧时刻计算反馈年龄。任一肩肘电机超过 100 ms 时撤除补偿。 */
#define ARM_GRAVITY_FEEDBACK_TIMEOUT_MS 100U

static ArmGravityTorque arm_gravity_update(const arm_control_t *arm, uint32_t now_ms)
{
    const DM_Motor_t *j2_motor = &arm->arm_j2_motor;
    const DM_Motor_t *j3_motor = &arm->arm_j3_motor;
    /*
     * 实测角和软件限位均以机械臂固定零位为基准。
     * JOINTx_TURN 用于把电机力矩方向映射为相对角变化方向，计算限位保护。
     * GRAV_ELBOW_DIR 在补偿模块中用于合成小臂姿态。
     */
    const ArmGravityJoint j2 = {
        j2_motor->relative_angle, j2_motor->min_relative_angle, j2_motor->max_relative_angle,
        JOINT2_TURN ? 1 : -1
    };
    const ArmGravityJoint j3 = {
        j3_motor->relative_angle, j3_motor->min_relative_angle, j3_motor->max_relative_angle,
        JOINT3_TURN > 0 ? 1 : -1
    };
    /* 达妙状态 1 表示已使能。J3 还需通过现有就绪及故障锁存检查。 */
    const uint8_t feedback_ready =
        j2_motor->arm_motor_measure->err == 1U &&
        j3_motor->arm_motor_measure->err == 1U &&
        (uint32_t)(now_ms - CAN_GetArmGravityFeedbackTime(CAN_joint2_MOTOR_ID)) <= ARM_GRAVITY_FEEDBACK_TIMEOUT_MS &&
        (uint32_t)(now_ms - CAN_GetArmGravityFeedbackTime(CAN_joint3_MOTOR_ID)) <= ARM_GRAVITY_FEEDBACK_TIMEOUT_MS &&
        DMM_J3_FeedbackReady();

    /* 仅主手正常跟随、反馈有效时可确认负载。拒绝在接入斜坡中增益。 */
    const uint8_t online = arm_ctrl_is_online();
    arm_load.ready = online && feedback_ready && ARM_GRAVITY_ENABLE == 1U &&
        arm_behaviour == ARM_CUSTOM_ANGLE && custom_track_state[1] == 2U &&
        custom_track_state[2] == 2U;
    return ArmGravity_Update(&j2, &j3, online, feedback_ready, now_ms);
}


/* VOFA+ 在线调参。前四项为空载值，后四项为有载值，PB13 平滑插值。
 * 各参数的上下界和每 2ms 最大步长集中在这里。 */
volatile float vofa_gravity_scale=1.0f, vofa_head_kg=1.80f, vofa_grip_nm=0.45f;
static float lp2=17.0f,ld2=1.5f,lp3=13.0f,ld3=1.25f;
typedef struct {
    const char *key;
    volatile float *value;
    float initial, low, high, step, goal;
} TuneParam;
#define PARAM(key,v,d,l,h,s) {key,&v,d,l,h,s,d}
static TuneParam tune[]={
    PARAM("P2",JOINT2_CONTORL_KP,13,9,17,0.015f),
    PARAM("D2",JOINT2_CONTORL_KD,1.2f,0.8f,1.8f,0.002f),
    PARAM("P3",JOINT3_CONTORL_KP,10,7,13,0.015f),
    PARAM("D3",JOINT3_CONTORL_KD,1,0.7f,1.5f,0.002f),
    PARAM("LP2",lp2,17,13,20,0.015f),
    PARAM("LD2",ld2,1.5f,1,2,0.002f),
    PARAM("LP3",lp3,13,10,16,0.015f),
    PARAM("LD3",ld3,1.25f,0.9f,1.8f,0.002f),
    PARAM("G",vofa_gravity_scale,1,0.8f,1.10f,0.0005f),
    PARAM("M",vofa_head_kg,1.80f,1.4f,1.8f,0.001f),
    PARAM("F",vofa_grip_nm,0.45f,0,0.45f,0.001f)
};
#undef PARAM
#define N_TUNE (sizeof(tune)/sizeof(tune[0]))
static int tune_ack;
static uint8_t tune_seq;
/* 仅接受完整的正十进制文本，最多 3 位小数，越界不执行。 */

/* PC 只在主手已经对齐并跟随后接管。0 主手，1 PC，2 暂停。
 * 每条指令只走 0.01 rad，无连续速度指令。断线不跳回主手。 */
extern volatile uint32_t pc_j1_ms;
extern uint8_t gripper_state;
volatile uint8_t pc_grip_request;
static uint8_t pc_mode, pc_ready;
static uint32_t pc_time, pc_grip_time;
static float pc_ref[4], pc_goal[4], pc_hand[4];
static DM_Motor_t *const pc_axes[4]={&arm_control.arm_j1_motor,&arm_control.arm_j2_motor,
    &arm_control.arm_j3_motor,&arm_control.arm_j4_motor};
static char pc_cmd[14];
/* CRC-8/ATM on the PC UART before accepting a motion command. */
static int pc_valid(char *s)
{
    const char hex[]="0123456789ABCDEF";
    uint8_t crc=0;
    unsigned n=strlen(s);
    if (n<6 || s[n-3]!='*') return 0;
    for(unsigned i=0;i<n-3;i++){
        crc^=(uint8_t)s[i];
        for(unsigned j=0;j<8;j++) crc=(uint8_t)((crc<<1)^((crc&128)?7:0));
    }
    if(s[n-2]!=hex[crc>>4] || s[n-1]!=hex[crc&15]) return 0;
    s[n-3]=0;
    return 1;
}

static void pc_hold(void)
{
    pc_mode=2;
    pc_grip_request=0;
    for(unsigned i=0;i<4;i++) pc_goal[i]=pc_ref[i];
}

static int pc_execute(uint32_t now)
{
    char *s=pc_cmd;
    if (!pc_valid(s)) return -27;
    if (!strcmp(s,"PCHOLD") && pc_mode) {pc_hold();return 22;}
    if (!pc_ready) return -20;
    if (!strcmp(s,"PCBACK") && pc_mode)
    {
        for(unsigned i=0;i<4;i++)
            if (!(fabsf(pc_hand[i]-pc_ref[i])<=0.03f)) return -21;
        pc_mode=0;pc_grip_request=0;return 23;
    }
    if (!strcmp(s,"PCON"))
    {
        for(unsigned i=0;i<4;i++)
        {
            float x=pc_axes[i]->relative_angle_set;
            if (!(x>=pc_axes[i]->min_relative_angle && x<=pc_axes[i]->max_relative_angle &&
                fabsf(x-pc_axes[i]->relative_angle)<0.12f)) return -22;
        }
        for(unsigned i=0;i<4;i++) pc_goal[i]=pc_ref[i]=pc_axes[i]->relative_angle_set;
        pc_mode=1;pc_time=now;return 20;
    }
    if (pc_mode!=1) return -23;
    if (!strcmp(s,"PCPING")) {pc_time=now;return 21;}
    if (!strcmp(s,"PCOPEN") || !strcmp(s,"PCCLOSE"))
    {
        if (now-arm_can_diag.grip.last_feedback_ms>80U ||
            get_DM_jiazhuan_motor_measure_point()->err!=1U ||
            (s[2]=='O' && (arm_load.requested || arm_load.ratio>0))) return -24;
        pc_grip_time=now;pc_grip_request=s[2]=='O'?1:2;return 24;
    }
    if (strlen(s)==5 && s[2]=='J' && s[3]>='1' && s[3]<='4' && (s[4]=='+' || s[4]=='-'))
    {
        unsigned i=s[3]-'1';
        DM_Motor_t *m=pc_axes[i];
        float x=pc_ref[i]+(s[4]=='+'?0.01f:-0.01f);
        if (!(x>=m->min_relative_angle && x<=m->max_relative_angle &&
            fabsf(x-m->relative_angle)<0.12f)) return -25;
        pc_goal[i]=x;pc_time=now;return 25;
    }
    return -26;
}

static void pc_update(void)
{
    uint32_t now=HAL_GetTick();
    pc_hand[0]=joint_angle_set.joint1_angle;pc_hand[1]=joint_angle_set.joint2_angle;
    pc_hand[2]=joint_angle_set.joint3_angle;pc_hand[3]=joint_angle_set.joint4_angle;
    pc_ready=arm_ctrl_is_online() && arm_behaviour==ARM_CUSTOM_ANGLE &&
        now-pc_j1_ms<=80U && now-arm_can_diag.j4.last_feedback_ms<=80U &&
        now-CAN_GetArmGravityFeedbackTime(CAN_joint2_MOTOR_ID)<=80U &&
        now-CAN_GetArmGravityFeedbackTime(CAN_joint3_MOTOR_ID)<=80U;
    for(unsigned i=0;i<4;i++)
        if (custom_track_state[i]!=2 || pc_axes[i]->arm_motor_measure->err!=1U) pc_ready=0;
    if (pc_grip_request && now-pc_grip_time>30U) pc_grip_request=0;
    static uint8_t rebase;
    if (pc_mode && !pc_ready && (!arm_ctrl_is_online() || arm_behaviour!=ARM_CUSTOM_ANGLE))
        rebase=1;
    if (pc_mode==1 && !pc_ready) pc_hold();
    if (pc_mode && rebase && arm_ctrl_is_online() && arm_behaviour==ARM_CUSTOM_ANGLE)
    {
        pc_hold();
        for(unsigned i=0;i<4;i++) pc_ref[i]=pc_goal[i]=pc_axes[i]->relative_angle;
        rebase=0;
    }
    if (pc_mode==1 && now-pc_time>400U) pc_hold();
    if (pc_cmd[0]) {tune_ack=pc_execute(now);pc_cmd[0]=0;}
    if (!pc_mode || arm_behaviour!=ARM_CUSTOM_ANGLE) return;
    for(unsigned i=0;i<4;i++)
    {
        float d=pc_goal[i]-pc_ref[i];
        pc_ref[i]+=d>0.0005f?0.0005f:d< -0.0005f?-0.0005f:d;
    }
    joint_angle_set.joint1_angle=pc_ref[0];joint_angle_set.joint2_angle=pc_ref[1];
    joint_angle_set.joint3_angle=pc_ref[2];joint_angle_set.joint4_angle=pc_ref[3];
}

static int tune_set(char *s)
{
    if (!strcmp(s,"RESET"))
    {
        for (unsigned i=0;i<N_TUNE;i++) tune[i].goal=tune[i].initial;
        return 99;
    }
    char *p=strchr(s,'=');
    if (!p || p==s) return -1;
    *p++=0;
    if (*p<'0'||*p>'9') return -1;
    unsigned v=0, scale=1;
    uint8_t point=0;
    for (;*p;p++)
    {
        if (*p=='.' && !point && p[1]) {point=1;continue;}
        if (*p<'0'||*p>'9'||v>100000U||scale>=1000U) return -1;
        v=v*10U+(*p-'0');
        if (point) scale*=10U;
    }
    const float x=(float)v/(float)scale;
    for (unsigned i=0;i<N_TUNE;i++)
        if (!strcmp(s,tune[i].key))
        {
            if (x<tune[i].low || x>tune[i].high) return -2;
            tune[i].goal=x;
            return (int)i+1;
        }
    return -1;
}
static void tune_step(void)
{
    static uint32_t last;
    uint8_t b[16];
    if (vofa_mail[0])
    {
        taskENTER_CRITICAL();
        for (unsigned i=0;i<16;i++) b[i]=vofa_mail[i];
        vofa_mail[0]=0U;
        taskEXIT_CRITICAL();
        uint32_t now=HAL_GetTick();
        if (arm_ctrl_is_online() && (!tune_ack || b[1]!=tune_seq || now-last>100U))
        {
            tune_seq=b[1]; last=now;
            if (!b[15] && b[2]=='P' && b[3]=='C') memcpy(pc_cmd,b+2,14);
            else tune_ack=b[15] ? -1 : tune_set((char *)&b[2]);
        }
    }
    for (unsigned i=0;i<N_TUNE;i++)
    {
        TuneParam *t=&tune[i];
        float val=*t->value, diff=t->goal-val;
        *t->value=diff>t->step ? val+t->step : diff < -t->step ? val-t->step : t->goal;
    }
}

/* 回传只占 USART1 的 TX，50 Hz，忙则跳过。主手验完 CRC 再转 JustFloat。 */
static void tune_plot(uint32_t now)
{
    static uint32_t last;
    static uint8_t packet[164];
    float v[40];
    const DM_Motor_t *a=&arm_control.arm_j2_motor,*b=&arm_control.arm_j3_motor;
    if (!vofa_link || now-last<20U || huart1.gState!=HAL_UART_STATE_READY || !arm_ctrl_is_online()) return;
    last=now;
    v[0]=a->relative_angle_set; v[1]=a->relative_angle;
    v[2]=b->relative_angle_set; v[3]=b->relative_angle;
    v[4]=a->arm_motor_measure->tor; v[5]=b->arm_motor_measure->tor;
    v[6]=arm_load.j2_ff; v[7]=arm_load.j3_ff;
    v[8]=a->motor_gyro; v[9]=b->motor_gyro;
    v[10]=a->arm_motor_measure->T_Rotor; v[11]=b->arm_motor_measure->T_Rotor;
    v[12]=arm_load.ratio; v[13]=get_DM_jiazhuan_motor_measure_point()->tor;
    v[14]=(float)tune_seq; v[15]=(float)tune_ack;
    for (unsigned i=0;i<N_TUNE;i++) v[16+i]=*tune[i].value;
    v[27]=(float)((now-CAN_GetArmGravityFeedbackTime(CAN_joint2_MOTOR_ID)<=100U &&
                   a->arm_motor_measure->err==1U ? 1:0) |
                  (now-CAN_GetArmGravityFeedbackTime(CAN_joint3_MOTOR_ID)<=100U &&
                   b->arm_motor_measure->err==1U ? 2:0));
    v[28]=pc_mode; v[29]=pc_ready;
    v[30]=pc_axes[0]->relative_angle_set;v[31]=pc_axes[0]->relative_angle;
    v[32]=pc_axes[3]->relative_angle_set;v[33]=pc_axes[3]->relative_angle;
    v[34]=get_DM_jiazhuan_motor_measure_point()->pos;v[35]=gripper_state;
    for(unsigned i=0;i<4;i++) v[36+i]=pc_hand[i]-pc_axes[i]->relative_angle_set;
    packet[0]=0x5A;packet[1]=0xD3;
    memcpy(packet+2,v,sizeof(v));
    Append_CRC16_Check_Sum(packet,sizeof(packet));
    (void)HAL_UART_Transmit_DMA(&huart1,packet,sizeof(packet));
}

void arm_task(void const *pvParameters)
{
  	TickType_t xLastWakeTime;
    const TickType_t xFrequency = 2; // 本工程 1000 Hz，周期 2 ms
    //wait a time 等待电机初始化
    vTaskDelay(Arm_INIT_time);
	
    arm_offset_init(&arm_control);  // 首次计算反馈和保持目标前，先装入固定零点
    arm_init(&arm_control);

    Arm_feedback_update(&arm_control);//反馈值
		 
	      xLastWakeTime = xTaskGetTickCount();
	while(1)
	{
        // CAN 收发队列只由 can_process_task 消费，避免同时出队。
	      tune_step();
        arm_set_mode(&arm_control);//给结构设置模式
		    arm_mode_change_control_transit(&arm_control);//改变模式时需要确保不会出现错误
	      Arm_feedback_update(&arm_control);//反馈更新的值
	      get_arm_control_data(&arm_control);
        pc_update(); // 解析最新数据，生成 joint_angle_set 目标角度
		    arm_set_control(&arm_control);      // 步骤2：基于最新的 joint_angle_set 设置控制目标
		    arm_control_loop(&arm_control);     // 步骤3：计算电机控制量
		  //控制量赋值
		   
        j1_can_set_current = arm_control.arm_j1_motor.given_current;
        j2_can_set_current = arm_control.arm_j2_motor.given_current;
        j3_can_set_current = arm_control.arm_j3_motor.given_current;
        j4_can_set_current = arm_control.arm_j4_motor.given_current;
		
      /* 退出自定义控制即清除补偿，重新进入时从零渐入。 */
      const uint32_t gravity_now_ms = HAL_GetTick();
      if (arm_control.arm_j1_motor.arm_motor_mode != ARM_MOTOR_CONTROL)
          ArmGravity_Reset(gravity_now_ms);

      if(arm_control.arm_j1_motor.arm_motor_mode==ARM_MOTOR_RAW)//当机械臂为无力模式的时候，全部电机模式为ARM_MOTOR_RAW模式
        {
					DMM_mit_ctrl(CAN_joint1_MOTOR_ID, j1_can_set_current, 0, 0, 0, 0);//kp,kd设置为0没有力矩输出
					DMM_mit_ctrl(CAN_joint2_MOTOR_ID, j2_can_set_current, 0, 0, 0, 0);    
					DMM_mit_ctrl(CAN_joint3_MOTOR_ID, j3_can_set_current, 0, 0, 0, 0);//kp,kd设置为0没有力矩输出			
					DMM_mit_ctrl(CAN_joint4_MOTOR_ID, j4_can_set_current, 0, 0, 0, 0);//kp,kd设置为0没有力矩输出

			
				}
			else if(arm_control.arm_j1_motor.arm_motor_mode==ARM_MOTOR_INIT)	
			{
			 
				DMM_mit_ctrl(CAN_joint1_MOTOR_ID, j1_can_set_current, 0, JOINT1_init_DM4310_KP, JOINT1_init_DM4310_KD, 0);//kp,kd设置为0没有力矩输出
				DMM_mit_ctrl(CAN_joint2_MOTOR_ID, j2_can_set_current, 0, JOINT2_init_DM10010_KP, JOINT2_init_DM10010_KD, 0);    
				DMM_mit_ctrl(CAN_joint3_MOTOR_ID, j3_can_set_current, 0, JOINT3_init_DM8009_KP, JOINT3_init_DM8009_KD, 0);//kp,kd设置为0没有力矩输出
				DMM_mit_ctrl(CAN_joint4_MOTOR_ID, j4_can_set_current, 0, JOINT4_init_DM6220_KP, JOINT4_init_DM6220_KD, 0);//kp,kd设置为0没有力矩输出
			}
			else if (arm_control.arm_j1_motor.arm_motor_mode==ARM_MOTOR_ENCONDE)
			{
		  
			DMM_mit_ctrl(CAN_joint1_MOTOR_ID, j1_can_set_current, 0, JOINT1_DM4310_KP,  JOINT1_DM4310_KD, JOINT1_DM4310_TOR);//kp,kd设置为0没有力矩输出		
			DMM_mit_ctrl(CAN_joint2_MOTOR_ID, j2_can_set_current, 0, JOINT2_DM10010_KP, JOINT2_DM10010_KD, JOINT2_DM10010_TOR);    
			DMM_mit_ctrl(CAN_joint3_MOTOR_ID, j3_can_set_current, 0, JOINT3_DM8009_KP,  JOINT3_DM8009_KD, JOINT3_DM8009_TOR);//kp,kd设置为0没有力矩输出
			DMM_mit_ctrl(CAN_joint4_MOTOR_ID, j4_can_set_current, 0, JOINT4_DM6220_KP,  JOINT4_DM6220_KD, JOINT4_DM6220_TOR);//kp,kd设置为0没有力矩输出		
			
				}
				else if (arm_control.arm_j1_motor.arm_motor_mode==ARM_MOTOR_CONTROL)
			{
		  
				/* 使用本周期的实测角度计算肩、肘两轴的附加力矩。 */
				const ArmGravityTorque gravity = arm_gravity_update(&arm_control, gravity_now_ms);
				/* 反馈未就绪(err==0)时不加刚度：上电时 pos 还是 0，relative 是错的，
				   直接给 kp 会让电机按错误目标猛抽（还可能堵转过温）。err==1 才闭环。 */
				fp32 kp1 = (arm_control.arm_j1_motor.arm_motor_measure->err != 0) ? JOINT1_CONTORL_KP : 0.0f;
				/* 只在确认有负载后提高肩肘刚度、阻尼，空载保留原调参。 */
                const fp32 load = arm_load.ratio;
                fp32 kp2 = (arm_control.arm_j2_motor.arm_motor_measure->err == 1) ? (JOINT2_CONTORL_KP + (lp2 - JOINT2_CONTORL_KP) * load) : 0.0f;
				fp32 kp3 = (arm_control.arm_j3_motor.arm_motor_measure->err == 1) ? (JOINT3_CONTORL_KP + (lp3 - JOINT3_CONTORL_KP) * load) : 0.0f;
				fp32 kp4 = (arm_control.arm_j4_motor.arm_motor_measure->err != 0) ? JOINT4_CONTORL_KP : 0.0f;
				DMM_mit_ctrl(CAN_joint1_MOTOR_ID,j1_can_set_current, 0,kp1,  JOINT1_CONTORL_KD, JOINT1_CONTORL_TOR);
				/* J2、J3 只用标定后的重力前馈。补偿退到零后，位置和速度环仍在工作。 */
				DMM_mit_ctrl(CAN_joint2_MOTOR_ID, j2_can_set_current, 0, kp2,  JOINT2_CONTORL_KD + (ld2 - JOINT2_CONTORL_KD) * load, gravity.j2_nm);
				DMM_mit_ctrl(CAN_joint3_MOTOR_ID, j3_can_set_current, 0, kp3,  JOINT3_CONTORL_KD + (ld3 - JOINT3_CONTORL_KD) * load, gravity.j3_nm);
				DMM_mit_ctrl(CAN_joint4_MOTOR_ID, j4_can_set_current, 0, kp4,  JOINT4_CONTORL_KD, JOINT4_CONTORL_TOR);
			}

		   tune_plot(HAL_GetTick());
           vTaskDelayUntil(&xLastWakeTime, xFrequency);

   
   }
}




uint16_t JOINT1_INIT_OFFSET_ECD=0.0f;  
uint16_t JOINT2_INIT_OFFSET_ECD=0.0f; 
uint16_t JOINT3_INIT_OFFSET_ECD=0.0f;
uint16_t JOINT4_INIT_OFFSET_ECD=0.0f; 


#define JOINT1_DIR  1
#define JOINT2_DIR  1   // 2026-12-16 恢复原先正常配置(主手 J2 与臂同向)
#define JOINT3_DIR  -1  // 12-14 版绝对式：J3 带负号，与主手 joint1_ecd 映射配套
#define JOINT4_DIR  1
//确定自定义控制器的方向和工程的适配
static const int8_t joint_dir[4] = {JOINT1_DIR, JOINT2_DIR, JOINT3_DIR, JOINT4_DIR};
#define ECD_MAX 4096
#define ECD_HALF (ECD_MAX / 2)

/* 主手行程按实臂下限、上限的顺序填写，单位为串口有符号计数。
   两端相同表示该轴尚未标定，沿用原角度换算。不能把上线姿态当成零点。 */
typedef struct
{
    int16_t at_min;
    int16_t at_max;
} hand_range_t;

/* 主手实测 pos 从零点端到另一端，按 DMA_CAN 的零偏和向零取整换算。
   肩 ID2  -2.99401093 -> -6.83852148 rad，计数  0 -> -2507，零点端对应实臂上限。
   肘 ID1  -1.31475544 -> -6.36739922 rad，计数 -5 -> -3299，零点端对应实臂下限。
   修改主手 Joint_1/2_Zero_angle 后要重新换算这里的计数。 */
static const hand_range_t hand_j2 = { -2507, 0 };
static const hand_range_t hand_j3 = { -5, -3299 };

static fp32 hand_to_joint(int16_t raw, const hand_range_t *range,
                          const DM_Motor_t *motor, int8_t old_dir)
{
    const int32_t span = (int32_t)range->at_max - range->at_min;
    if (span == 0)
        return (fp32)raw * MOTOR_ECD_TO_RAD * old_dir;

    /* 端点顺序已包含方向，J3 不再额外取负。保留超出行程的差值供对齐检查，
       真正下发前仍由 DM_joint_relative_angle_limit 统一做斜坡和限位。 */
    const fp32 fraction = (fp32)(raw - range->at_min) / (fp32)span;
    return motor->min_relative_angle +
           fraction * (motor->max_relative_angle - motor->min_relative_angle);
}

static void get_arm_control_data(arm_control_t *get_data) {
    if (get_data == NULL || get_data->arm_ctrl == NULL) return;
    
    /* 主手 DMA_CAN 发的就是有符号多圈绝对计数，插线时不能再把当前姿态清零，
       否则主手角与 relative_angle 基准不一致，连上就会冲到对面限位。 */
    if (!arm_ctrl_is_online()) return;

    taskENTER_CRITICAL();
    local_ctrl.joint_data = get_data->arm_ctrl->joint_data;
    taskEXIT_CRITICAL();

    /* 字段映射沿用原工程顺序：raw_ecd[0..3] 依次对应 J1/J2/J3/J4。 */
    int16_t raw_ecd[4] = {
        (int16_t)local_ctrl.joint_data.joint4_ecd,
        (int16_t)local_ctrl.joint_data.joint2_ecd,
        (int16_t)local_ctrl.joint_data.joint1_ecd,
        (int16_t)local_ctrl.joint_data.joint3_ecd
    };

    fp32 joint_rad[4];
    joint_rad[0] = raw_ecd[0] * MOTOR_ECD_TO_RAD * joint_dir[0] * ARM_J1_BELT_RATIO;
    joint_rad[1] = hand_to_joint(raw_ecd[1], &hand_j2, &get_data->arm_j2_motor, joint_dir[1]);
    joint_rad[2] = hand_to_joint(raw_ecd[2], &hand_j3, &get_data->arm_j3_motor, joint_dir[2]);
    joint_rad[3] = raw_ecd[3] * MOTOR_ECD_TO_RAD * joint_dir[3];
    for (uint8_t i = 0; i < 4; i++)
    {
        arm_follow_diag[i].raw_ecd = raw_ecd[i];
        joint_multi_circle[i].total_angle = joint_rad[i];  // 保留供 Watch 观察
    }

    joint_angle_set.joint1_angle = joint_rad[0];
    joint_angle_set.joint2_angle = joint_rad[1];
    joint_angle_set.joint3_angle = joint_rad[2];
    joint_angle_set.joint4_angle = joint_rad[3];

    // 不在自定义控制器模式时把跟随状态复位。
    // 无力模式(ARM_MOTOR_RAW)走的是 DM_joint_raw_angle_control，不经过
    // DM_joint_relative_angle_limit，所以必须在每周期都会执行到的这里清，
    // 否则 自定义 -> 无力(手掰过) -> 自定义 时斜坡起点不对，进档会先滑错方向。
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        custom_track_state[0] = 0;
        custom_track_state[1] = 0;
        custom_track_state[2] = 0;
        custom_track_state[3] = 0;
    }
}
/**
  * @brief          初始化"arm_control"变量，包括pid初始化， 遥控器指针初始化，机械臂电机指针初始化
  * @param[out]     init:"arm_control"变量指针.
  * @retval         none
  */
static void arm_init(arm_control_t *init)
{

		//电机数据指针获取
    init->arm_j1_motor.arm_motor_measure = get_DM_joint1_motor_measure_point();
    init->arm_j2_motor.arm_motor_measure = get_DM_joint2_motor_measure_point();
    init->arm_j3_motor.arm_motor_measure = get_DM_joint3_motor_measure_point();
    init->arm_j4_motor.arm_motor_measure = get_DM_joint4_motor_measure_point();
    init->arm_jiazhua_motor.arm_motor_measure=get_DM_jiazhuan_motor_measure_point();
		
    //遥控器数据指针获取
    init->Arm_rc_ctrl = get_remote_control_point();//DBUS遥控器指针
		init->arm_ctrl = get_arm_control_point();//机械臂指针
     vTaskDelay(motor_time);
     DMM_enable_motor_mode(CAN_joint1_MOTOR_ID,MIT_MODE);
		 vTaskDelay(motor_time);
     DMM_enable_motor_mode(CAN_joint2_MOTOR_ID,MIT_MODE);
	   vTaskDelay(motor_time);
     DMM_enable_motor_mode(CAN_joint3_MOTOR_ID,MIT_MODE);
     vTaskDelay(motor_time);
     DMM_enable_motor_mode(CAN_joint4_MOTOR_ID,MIT_MODE);
		 vTaskDelay(motor_time);
     // 夹爪由 joint_task 管理，无力档不在此处使能。
		 vTaskDelay(motor_time);
    //初始化电机模式
    init->arm_j1_motor.arm_motor_mode = init->arm_j1_motor.last_arm_motor_mode = ARM_MOTOR_RAW;
    init->arm_j2_motor.arm_motor_mode = init->arm_j2_motor.last_arm_motor_mode = ARM_MOTOR_RAW;
    init->arm_j3_motor.arm_motor_mode = init->arm_j3_motor.last_arm_motor_mode = ARM_MOTOR_RAW;
    init->arm_j4_motor.arm_motor_mode = init->arm_j4_motor.last_arm_motor_mode = ARM_MOTOR_RAW;
 
 

    Arm_feedback_update(init);

    //将电机初始的角度与角速度初始化为目标角度与速度
    init->arm_j1_motor.relative_angle_set = init->arm_j1_motor.relative_angle;
    init->arm_j2_motor.relative_angle_set = init->arm_j2_motor.relative_angle;
    init->arm_j3_motor.relative_angle_set = init->arm_j3_motor.relative_angle;
		init->arm_j4_motor.relative_angle_set = init->arm_j4_motor.relative_angle;
   

}

/*@brief 初始化机械臂关节偏移量与角度范围
 * 初始位姿的电机偏移量根据实际情况修改。
 */

void arm_offset_init(arm_control_t *init)
{
	
    // 固定标定零点，实臂反馈和发送目标共用同一偏移。
    init->arm_j1_motor.offset_rad = JOINT1_ZERO_RAD;
    init->arm_j1_motor.min_relative_angle = JOINT1_MIN_RAD + ARM_MARGIN_RAD;
    init->arm_j1_motor.max_relative_angle = JOINT1_MAX_RAD - ARM_MARGIN_RAD;
//    fp32 joint2_init_rad=0.0f;
//	 fp32 joint3_init_rad=0.0f;
    init->arm_j2_motor.offset_rad = JOINT2_ZERO_RAD;
    init->arm_j2_motor.min_relative_angle = JOINT2_MIN_RAD + ARM_MARGIN_J23_RAD;
    init->arm_j2_motor.max_relative_angle = JOINT2_MAX_RAD - ARM_MARGIN_J23_RAD;

    init->arm_j3_motor.offset_rad = JOINT3_ZERO_RAD;
    init->arm_j3_motor.min_relative_angle = JOINT3_MIN_RAD + ARM_MARGIN_J23_RAD;
    init->arm_j3_motor.max_relative_angle = JOINT3_MAX_RAD - ARM_MARGIN_J23_RAD;

    init->arm_j4_motor.offset_rad = JOINT4_ZERO_RAD;
    init->arm_j4_motor.min_relative_angle = JOINT4_MIN_RAD + ARM_MARGIN_RAD;
    init->arm_j4_motor.max_relative_angle = JOINT4_MAX_RAD - ARM_MARGIN_RAD;
	
}



/**
  * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
  * @param[out]     arm_control_loop:"arm_control"变量指针.
  * @retval         none
  */
static void arm_control_loop(arm_control_t *control_loop)
{
    if (control_loop == NULL)
    {
        return;
    }
    if (control_loop->arm_j1_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        DM_joint_raw_angle_control(&control_loop->arm_j1_motor);
    }
		 
		else if (control_loop->arm_j1_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j1_motor);
    }

    else if (control_loop->arm_j1_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j1_motor);
    }
     else if (control_loop->arm_j1_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j1_motor);
    }
		
    if (control_loop->arm_j2_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        DM_joint_raw_angle_control(&control_loop->arm_j2_motor);
    }
		 else if (control_loop->arm_j2_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j2_motor);
    }
    else if (control_loop->arm_j2_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j2_motor);
    }
		else if (control_loop->arm_j2_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j2_motor);
    }

    if (control_loop->arm_j3_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        DM_joint_raw_angle_control(&control_loop->arm_j3_motor);
    }
		    else if (control_loop->arm_j3_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j3_motor);
    }
    else if (control_loop->arm_j3_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j3_motor);
    }
       else if (control_loop->arm_j3_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j3_motor);
    }
		
    if (control_loop->arm_j4_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        DM_joint_raw_angle_control(&control_loop->arm_j4_motor);
    }
		  else if (control_loop->arm_j4_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j4_motor);
    }
    else if (control_loop->arm_j4_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j4_motor);
    }
    else if (control_loop->arm_j4_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_control(&control_loop->arm_j4_motor);
    }

	
		
}


static void DM_joint_raw_angle_control(DM_Motor_t *arm_motor)
{
    if (arm_motor == NULL)
    {
        return;
    }
    arm_motor->current_set = arm_motor->raw_cmd_current;
    arm_motor->given_current = arm_motor->current_set;
}

//达妙电机采用电机内部的MIT模式的位置控制，直接发送控制位置
static void DM_joint_relative_angle_control(DM_Motor_t *arm_motor)
{
    if (arm_motor == NULL)
    {
        return;
    }
    if(arm_motor==&(arm_control.arm_j1_motor))
    {
#if JOINT1_TURN
    arm_motor->current_set = arm_motor->relative_angle_set ;
#else
    arm_motor->current_set = -arm_motor->relative_angle_set ;
#endif
    }
    if(arm_motor==&(arm_control.arm_j2_motor))
    {
#if JOINT2_TURN
    arm_motor->current_set = arm_motor->relative_angle_set ;
#else
    arm_motor->current_set = -arm_motor->relative_angle_set ;
#endif
    }
		    if(arm_motor==&(arm_control.arm_j3_motor))
    {
#if JOINT3_TURN > 0
    arm_motor->current_set = arm_motor->relative_angle_set ;
#else
    arm_motor->current_set = -arm_motor->relative_angle_set ;
#endif
    }
   
		    if(arm_motor==&(arm_control.arm_j4_motor))
    {
#if JOINT4_TURN
    arm_motor->current_set = arm_motor->relative_angle_set ;
#else
    arm_motor->current_set = -arm_motor->relative_angle_set ;
#endif
    }
    arm_motor->given_current = arm_motor->current_set + arm_motor->offset_rad;
		
			
		
}
/**
  * @brief          设置机械臂控制设定值，控制值是通过arm_behaviour_control_set函数设置的
  *                 该函数相当于是获取控制值
  * @param[out]     set_control:"arm_control"变量指针.
  * @retval         none
  */

static void arm_set_control(arm_control_t *set_control)
{
    if (set_control == NULL)
    {
        return;
    }
   
    fp32 add_j1 = 0.0f;
    fp32 add_j2 = 0.0f;
    fp32 add_j3 = 0.0f;
    fp32 add_j4 = 0.0f;
	  
    Arm_behaviour_control_set(&add_j1, &add_j2,&add_j3,&add_j4 ,set_control);
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        for (uint8_t i = 0; i < 4U; ++i)
            arm_follow_note(i, FOLLOW_OTHER_MODE);
    }

    // -------------------------- Joint1：根据模式设置目标 --------------------------
    if (set_control->arm_j1_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        set_control->arm_j1_motor.raw_cmd_current = add_j1; // 无力模式下电流为 0（因 joint1 在无力模式下是 0）
    }
   else if (set_control->arm_j1_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        // 闭环模式：设置目标角度，并限位（防止超出机械范围）
        DM_joint_relative_angle_limit(&set_control->arm_j1_motor, add_j1);
    }
   	else if (set_control->arm_j1_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        // 闭环模式：设置目标角度，并限位（防止超出机械范围）
        DM_joint_relative_angle_limit(&set_control->arm_j1_motor, add_j1);
    }
		else if (set_control->arm_j1_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
     
        DM_joint_relative_angle_limit(&set_control->arm_j1_motor, add_j1);
    }

    if (set_control->arm_j2_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        set_control->arm_j2_motor.raw_cmd_current = add_j2;
    }
		  else if (set_control->arm_j2_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j2_motor, add_j2);
    }
    else if (set_control->arm_j2_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j2_motor, add_j2);
    }
		 else if (set_control->arm_j2_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j2_motor, add_j2);
    }

    if (set_control->arm_j3_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        set_control->arm_j3_motor.raw_cmd_current = add_j3;
    }
		  else if (set_control->arm_j3_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j3_motor, add_j3);
    }
    else if (set_control->arm_j3_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j3_motor, add_j3);
    }
		else if (set_control->arm_j3_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j3_motor, add_j3);
    }
    // -------------------------- Joint4：闭环固定角度 --------------------------
    if (set_control->arm_j4_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        set_control->arm_j4_motor.raw_cmd_current = add_j4;
    }
		  else if (set_control->arm_j4_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j4_motor, add_j4);
    }
    else if (set_control->arm_j4_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j4_motor, add_j4);
    }
		 else if (set_control->arm_j4_motor.arm_motor_mode == ARM_MOTOR_CONTROL)
    {
        DM_joint_relative_angle_limit(&set_control->arm_j4_motor, add_j4);
    }



}


static void DM_joint_relative_angle_limit(DM_Motor_t *arm_motor, fp32 joint_angle)
{
    if (arm_motor == NULL) return;

    volatile fp32 new_target_angle = 0.0f;
    arm_follow_reason_t reason = FOLLOW_OTHER_MODE;


    // 关节索引：J1=0, J2=1, J3=2, J4=3
    uint8_t idx = 0;
    if      (arm_motor == &arm_control.arm_j2_motor) idx = 1;
    else if (arm_motor == &arm_control.arm_j3_motor) idx = 2;
    else if (arm_motor == &arm_control.arm_j4_motor) idx = 3;

    /* 自定义控制器离线（超时见 ARM_CTRL_TIMEOUT_MS）时不追随目标：
       保持当前位姿，避免目标恒为 0 时机械臂自己跑向零点、撞上行程端。 */
    if (arm_behaviour == ARM_CUSTOM_ANGLE && !arm_ctrl_is_online())
    {
        arm_follow_note(idx, FOLLOW_OFFLINE);
        /* 反馈没就绪时先什么都不做（kp 那边已经压成 0） */
        if (arm_motor->arm_motor_measure->err == 0U)
        {
            custom_track_state[idx] = 0U;
            return;
        }
        /* 只在断线那一刻定格一次：目标锁在当时的实际位置，之后不再跟随，
           这样才能保持刚度顶住重力；每周期跟实际位置 = 零误差 = 不给力 = 会往下掉 */
        if (!custom_hold_latched[idx])
        {
            arm_motor->relative_angle_set = arm_motor->relative_angle;
            custom_hold_latched[idx] = 1U;
        }
        custom_track_state[idx] = 0U;   /* 重新上线时重新取基准 */
        return;
    }
    custom_hold_latched[idx] = 0U;      /* 在线：解除锁定 */

    /* J1 进档或重连时若实际位置已在工作区外，直接限幅会跳到远处边界。
       此时位置目标取反馈值，等起点进入范围再取基准。正常跟随时的超调仍由原限位处理。 */
    if (idx == 0U)
    {
        const fp32 low = arm_motor->min_relative_angle;
        const fp32 high = arm_motor->max_relative_angle;
        const uint8_t old_outside = (arm_motor->relative_angle_set < low ||
                                     arm_motor->relative_angle_set > high);
        if (old_outside || (arm_behaviour == ARM_CUSTOM_ANGLE && custom_track_state[0] == 0U))
        {
            if (arm_motor->relative_angle < low || arm_motor->relative_angle > high)
            {
                arm_motor->relative_angle_set = arm_motor->relative_angle;
                custom_track_state[0] = 0U;
                arm_follow_note(0U, FOLLOW_J1_OUTSIDE);
                return;
            }
            if (old_outside)
                arm_motor->relative_angle_set = arm_motor->relative_angle;
        }
    }

    if (idx == 2U)
    {
        static uint8_t needs_rebase = 1U;
        if (!DMM_J3_FeedbackReady())
        {
            needs_rebase = 1U;
            custom_track_state[idx] = 0U;
            if (arm_behaviour == ARM_CUSTOM_ANGLE)
                arm_follow_note(idx, FOLLOW_J3_FEEDBACK);
            return;
        }
        if (needs_rebase)
        {
            /* 新反馈到来后，以实测位置为起点，不追失联前的旧目标。 */
            arm_motor->relative_angle_set = arm_motor->relative_angle;
            needs_rebase = 0U;
        }
    }

    if (arm_behaviour == ARM_CUSTOM_ANGLE)
    {
        // 取本关节对应的控制器读数
        fp32 ctrl_angle = joint_angle_set.joint1_angle;
        if      (idx == 1) ctrl_angle = joint_angle_set.joint2_angle;
        else if (idx == 2) ctrl_angle = joint_angle_set.joint3_angle;
        else if (idx == 3) ctrl_angle = joint_angle_set.joint4_angle;

        arm_follow_diag[idx].gap = ctrl_angle - arm_motor->relative_angle;
        /* 进档前每周期检查，直到对齐。进入过渡或跟随阶段后不重复检查。 */
        if (custom_track_state[idx] == 0 &&
            arm_motor->arm_motor_measure->err != 0 &&
            fabsf(ctrl_angle - arm_motor->relative_angle) > ARM_ALIGN_GAP_RAD)
        {
            arm_motor->relative_angle_set = arm_motor->relative_angle;  // 原地保持，不追
            arm_follow_note(idx, FOLLOW_ALIGN);
            return;
        }

        if (custom_track_state[idx] == 0 && arm_motor->arm_motor_measure->err != 0)
        {
            // 进档第一帧：把斜坡起点拉到当前实际位置（上一个模式可能被手掰过，
            // 留下的 relative_angle_set 不可信），然后进入过渡期，慢速滑向旋钮位置。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
            custom_ramp_step[idx] = CUSTOM_TARGET_SLEW_STEP;
            custom_track_state[idx] = 1;
        }

        // 目标就是旋钮的绝对读数，靠每周期限速逼近
        new_target_angle = ctrl_angle;
        reason = (custom_track_state[idx] == 1U) ? FOLLOW_RAMP : FOLLOW_TRACK;

        if (custom_track_state[idx] == 1)
        {
            /* 主手超过限位时只能到达软限位。此时同时核对实际反馈，
               避免目标卡在慢速过渡，也避免实臂尚未跟上就切快速跟随。 */
            fp32 reachable = ctrl_angle;
            if (reachable > arm_motor->max_relative_angle) reachable = arm_motor->max_relative_angle;
            if (reachable < arm_motor->min_relative_angle) reachable = arm_motor->min_relative_angle;

            const fp32 step = custom_ramp_step[idx];
            if (new_target_angle > arm_motor->relative_angle_set + step)
                new_target_angle = arm_motor->relative_angle_set + step;
            else if (new_target_angle < arm_motor->relative_angle_set - step)
                new_target_angle = arm_motor->relative_angle_set - step;

            custom_ramp_step[idx] = step + CUSTOM_RAMP_STEP_INC;
            if (custom_ramp_step[idx] > CUSTOM_RAMP_STEP_MAX)
                custom_ramp_step[idx] = CUSTOM_RAMP_STEP_MAX;

            if (fabsf(new_target_angle - reachable) < CUSTOM_ALIGN_BAND &&
                (reachable == ctrl_angle || fabsf(arm_motor->relative_angle - reachable) < CUSTOM_ALIGN_BAND))
                custom_track_state[idx] = 2;
        }
        else
        {
            // 跟随期：高速限速等效于直接跟，只挡读数毛刺
            if (new_target_angle > arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_FAST)
                new_target_angle = arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_FAST;
            else if (new_target_angle < arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_FAST)
                new_target_angle = arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_FAST;
        }
    }
    else
    {
        // 其他模式（遥控器/初始）：目标角度 = 上一次目标角度 + 增量
        new_target_angle = arm_motor->relative_angle_set + joint_angle;
        custom_track_state[idx] = 0;    // 离开自定义模式，下次进档重新取基准
    }


    // 角度限位（防止超出机械范围）
    if (new_target_angle > arm_motor->max_relative_angle)
    {
        new_target_angle = arm_motor->max_relative_angle;
        reason = FOLLOW_LIMIT_HIGH;
    }
    else if (new_target_angle < arm_motor->min_relative_angle)
    {
        new_target_angle = arm_motor->min_relative_angle;
        reason = FOLLOW_LIMIT_LOW;
    }

    arm_motor->relative_angle_set = new_target_angle;
    if (arm_behaviour == ARM_CUSTOM_ANGLE)
    {
        if (arm_motor->arm_motor_measure->err == 0U)
            reason = FOLLOW_NO_KP;
        arm_follow_note(idx, reason);
    }
}
/**
  * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
  * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
  * @retval         none
  */
static void Arm_feedback_update(arm_control_t *feedback_update)
{
  if(feedback_update==NULL)
	{
	return;
	}

    /* 补使能限频：每 50 个周期(100ms)补一次，而不是每 2ms 无脑补。
       原因：每周期 4 帧 MIT + 4 帧补使能 = 8 帧/2ms(4000 帧/s)，
       而 can_process_task 每 1ms 只搬 3 帧(3 个硬件邮箱，3000 帧/s)，
       队列会饱和、后入队的帧被静默丢弃。 */
    static uint16_t re_enable_tick = 0;
    uint8_t do_re_enable = 0;
    if (++re_enable_tick >= 50) { re_enable_tick = 0; do_re_enable = 1; }

    // 夹爪开合标定直接使用电机 pos，没有额外零点偏移。
    feedback_update->arm_jiazhua_motor.relative_angle = feedback_update->arm_jiazhua_motor.arm_motor_measure->pos;
    feedback_update->arm_jiazhua_motor.motor_gyro = feedback_update->arm_jiazhua_motor.arm_motor_measure->vel;

    //机械臂数据更新
#if JOINT1_TURN
    feedback_update->arm_j1_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j1_motor.arm_motor_measure->pos,feedback_update->arm_j1_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint1_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j1_motor.relative_angle = -(feedback_update->arm_j1_motor.arm_motor_measure->pos-feedback_update->arm_j1_motor.offset_rad);
#endif
    feedback_update->arm_j1_motor.motor_gyro = feedback_update->arm_j1_motor.arm_motor_measure->vel;
    if(do_re_enable && feedback_update->arm_j1_motor.arm_motor_measure->err==0)//防止机器人掉电达妙电机失能，重新使能
    {
        DMM_enable_motor_mode(CAN_joint1_MOTOR_ID,MIT_MODE);
        //printf("CAN_DM_J1_enable\n");
    }	
#if JOINT2_TURN
    feedback_update->arm_j2_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j2_motor.arm_motor_measure->pos,feedback_update->arm_j2_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint2_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j2_motor.relative_angle = -(feedback_update->arm_j2_motor.arm_motor_measure->pos-feedback_update->arm_j2_motor.offset_rad);
#endif
    feedback_update->arm_j2_motor.motor_gyro = feedback_update->arm_j2_motor.arm_motor_measure->vel;
    if(do_re_enable && feedback_update->arm_j2_motor.arm_motor_measure->err==0)//防止机器人掉电达妙电机失能，重新使能
    {
        DMM_enable_motor_mode(CAN_joint2_MOTOR_ID,MIT_MODE);
        //printf("CAN_DM_J2_enable\n");
    }	 
#if JOINT3_TURN > 0
    feedback_update->arm_j3_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j3_motor.arm_motor_measure->pos,feedback_update->arm_j3_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint3_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j3_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->arm_j3_motor.arm_motor_measure->pos,feedback_update->arm_j3_motor.offset_rad);
#endif
    feedback_update->arm_j3_motor.motor_gyro = feedback_update->arm_j3_motor.arm_motor_measure->vel;
    if(do_re_enable && feedback_update->arm_j3_motor.arm_motor_measure->err==0)//防止机器人掉电达妙电机失能，重新使能
    {
        DMM_enable_motor_mode(CAN_joint3_MOTOR_ID,MIT_MODE);
        //printf("CAN_DM_J3_enable\n");
    }	 		
#if JOINT4_TURN
    feedback_update->arm_j4_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j4_motor.arm_motor_measure->pos,feedback_update->arm_j4_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint4_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j4_motor.relative_angle = -(feedback_update->arm_j4_motor.arm_motor_measure->pos-feedback_update->arm_j4_motor.offset_rad);
#endif
    feedback_update->arm_j4_motor.motor_gyro = feedback_update->arm_j4_motor.arm_motor_measure->vel;
    if(do_re_enable && feedback_update->arm_j4_motor.arm_motor_measure->err==0)//防止机器人掉电达妙电机失能，重新使能
    {
        DMM_enable_motor_mode(CAN_joint4_MOTOR_ID,MIT_MODE);
        //printf("CAN_DM_J4_enable\n");
    }	 



}
/**
  * @brief          计算ecd与offset_ecd之间的相对角度
  * @param[in]      ecd: 电机当前编码
  * @param[in]      offset_ecd: 电机中值编码
  * @retval         相对角度，单位rad
  */
//static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
//{
//    int32_t relative_ecd = ecd - offset_ecd;
//    if (relative_ecd > HALF_ECD_RANGE)
//    {
//        relative_ecd -= ECD_RANGE;
//    }
//    else if (relative_ecd < -HALF_ECD_RANGE)
//    {
//        relative_ecd += ECD_RANGE;
//    }

//    return relative_ecd * MOTOR_ECD_TO_RAD;
//}


static fp32 motor_ecd_to_angle_change(fp32 pos, fp32 offset)
{
    return pos - offset;
}


/**
  * @brief          设置机械臂控制模式，主要在'arm_behaviour_mode_set'函数中改变
  * @param[out]     arm_set_mode:"arm_control"变量指针.
  * @retval         none
  */
static void arm_set_mode(arm_control_t *arm_set_mode_set)
{
     if(arm_set_mode_set==NULL)
		 {
		 return;
		 }
  Arm_behaviour_mode_set(arm_set_mode_set);
}


/**
  * @brief          机械臂模式改变，有些参数需要改变，例如控制电流设定值应该变成当前电流设定值
  * @param[out]     arm_mode_change:"arm_control"变量指针.
  * @retval         none
  */
static void arm_mode_change_control_transit(arm_control_t *arm_mode_change)
{
  if(arm_mode_change==NULL)
	{
	return;
	}
	//判断当前的模式为什么模式防止出错
	if(arm_mode_change->arm_j1_motor.last_arm_motor_mode!=ARM_MOTOR_RAW&&arm_mode_change->arm_j1_motor.arm_motor_mode==ARM_MOTOR_RAW)
	{
        arm_mode_change->arm_j1_motor.raw_cmd_current = arm_mode_change->arm_j1_motor.current_set = arm_mode_change->arm_j1_motor.given_current;
	}
	 	else if (arm_mode_change->arm_j1_motor.last_arm_motor_mode != ARM_MOTOR_INIT && arm_mode_change->arm_j1_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        arm_mode_change->arm_j1_motor.relative_angle_set = arm_mode_change->arm_j1_motor.relative_angle;
    }
	else if (arm_mode_change->arm_j1_motor.last_arm_motor_mode != ARM_MOTOR_ENCONDE && arm_mode_change->arm_j1_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        arm_mode_change->arm_j1_motor.relative_angle_set = arm_mode_change->arm_j1_motor.relative_angle;
    }
    /* 即使主手离线时切到无力档，重新接管 J1 也要从最新位置检查工作区。 */
    if (arm_mode_change->arm_j1_motor.arm_motor_mode == ARM_MOTOR_RAW)
    {
        custom_track_state[0] = 0U;
        custom_hold_latched[0] = 0U;
    }
    arm_mode_change->arm_j1_motor.last_arm_motor_mode = arm_mode_change->arm_j1_motor.arm_motor_mode;

			//判断当前的模式为什么模式防止出错
	if(arm_mode_change->arm_j2_motor.last_arm_motor_mode!=ARM_MOTOR_RAW&&arm_mode_change->arm_j2_motor. arm_motor_mode==ARM_MOTOR_RAW)
	{
        arm_mode_change->arm_j2_motor.raw_cmd_current = arm_mode_change->arm_j2_motor.current_set = arm_mode_change->arm_j2_motor.given_current;
	}
	 else if (arm_mode_change->arm_j2_motor.last_arm_motor_mode != ARM_MOTOR_INIT && arm_mode_change->arm_j2_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        arm_mode_change->arm_j2_motor.relative_angle_set = arm_mode_change->arm_j2_motor.relative_angle;
    }
	else if (arm_mode_change->arm_j2_motor.last_arm_motor_mode != ARM_MOTOR_ENCONDE && arm_mode_change->arm_j2_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        arm_mode_change->arm_j2_motor.relative_angle_set = arm_mode_change->arm_j2_motor.relative_angle;
    }
		
    arm_mode_change->arm_j2_motor.last_arm_motor_mode = arm_mode_change->arm_j2_motor.arm_motor_mode;

			//判断当前的模式为什么模式防止出错
	if(arm_mode_change->arm_j3_motor.last_arm_motor_mode!=ARM_MOTOR_RAW&&arm_mode_change->arm_j3_motor.arm_motor_mode==ARM_MOTOR_RAW)
	{
        arm_mode_change->arm_j3_motor.raw_cmd_current = arm_mode_change->arm_j3_motor.current_set = arm_mode_change->arm_j3_motor.given_current;
	}
	else if (arm_mode_change->arm_j3_motor.last_arm_motor_mode != ARM_MOTOR_INIT && arm_mode_change->arm_j3_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        arm_mode_change->arm_j3_motor.relative_angle_set = arm_mode_change->arm_j3_motor.relative_angle;
    } 
	else if (arm_mode_change->arm_j3_motor.last_arm_motor_mode != ARM_MOTOR_ENCONDE && arm_mode_change->arm_j3_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        arm_mode_change->arm_j3_motor.relative_angle_set = arm_mode_change->arm_j3_motor.relative_angle;
    }
    arm_mode_change->arm_j3_motor.last_arm_motor_mode = arm_mode_change->arm_j3_motor.arm_motor_mode;

			//判断当前的模式为什么模式防止出错
	if(arm_mode_change->arm_j4_motor.last_arm_motor_mode!=ARM_MOTOR_RAW&&arm_mode_change->arm_j4_motor.arm_motor_mode==ARM_MOTOR_RAW)
	{
        arm_mode_change->arm_j4_motor.raw_cmd_current = arm_mode_change->arm_j4_motor.current_set = arm_mode_change->arm_j4_motor.given_current;
	}
	else if (arm_mode_change->arm_j4_motor.last_arm_motor_mode != ARM_MOTOR_INIT && arm_mode_change->arm_j4_motor.arm_motor_mode == ARM_MOTOR_INIT)
    {
        arm_mode_change->arm_j4_motor.relative_angle_set = arm_mode_change->arm_j4_motor.relative_angle;
    } 
	else if (arm_mode_change->arm_j4_motor.last_arm_motor_mode != ARM_MOTOR_ENCONDE && arm_mode_change->arm_j4_motor.arm_motor_mode == ARM_MOTOR_ENCONDE)
    {
        arm_mode_change->arm_j4_motor.relative_angle_set = arm_mode_change->arm_j4_motor.relative_angle;
    }
    arm_mode_change->arm_j4_motor.last_arm_motor_mode = arm_mode_change->arm_j4_motor.arm_motor_mode;
		
}


