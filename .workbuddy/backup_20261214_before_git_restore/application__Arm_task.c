#include "Arm_task.h"
#include "dm_motor_drv.h"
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
fp32 JOINT2_CONTORL_KP = 10.0f;//J2=4340(28Nm/V10)：同KP出力是4310的2.8倍，降到10防堵转过温
fp32 JOINT2_CONTORL_KD = 1.2f;//4340阻尼
fp32 JOINT2_CONTORL_TOR =0.0f;
fp32 JOINT3_CONTORL_KP = 10.0f;//J3=4340(28Nm/V10)：与J2同档，兼顾跟随与不过温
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


/* 仅 J2、J3、J4。保留原 arm_set_control 和 arm_control_loop。
 * 前置条件全过（arm_ready=1）即直接使能，arm_enable 自动置 1；
 * 运行中写 arm_enable=0 请求停机。 */
volatile uint32_t arm_enable;
volatile uint8_t arm_ready;
static DM_Motor_t *const axes[3] = {
    &arm_control.arm_j2_motor, &arm_control.arm_j3_motor, &arm_control.arm_j4_motor
};
static uint8_t enabled, tracking, link_ok;
static uint32_t link_epoch, accepted_epoch, enable_ms, ramp_ms;
static fp32 hand_angle[3];

/* Keil Watch 展开 arm_last_stop。只记录实际停机，不被待机检查刷新。 */
typedef enum {
    STOP_NONE, STOP_HAND, STOP_MODE, STOP_HAND_SEQUENCE, STOP_J3_DRIVER,
    STOP_CAN_ID, STOP_CAN_TIMEOUT, STOP_MOTOR, STOP_LIMIT, STOP_TEMP,
    STOP_SPEED, STOP_TORQUE, STOP_ALIGNMENT, STOP_ERROR, STOP_LOAD,
    STOP_NO_MOTION, STOP_COMMAND, STOP_TASK_DELAY, STOP_QUEUE, STOP_ENABLE_TIMEOUT
} arm_stop_cause_t;

volatile struct {
    arm_stop_cause_t cause;
    uint8_t joint, following, status;
    uint32_t tick_ms, since_enable_ms, feedback_age_ms, cycle_ms, queue_count;
    fp32 hand, target, actual, velocity, torque, mos, rotor;
} arm_last_stop;

/* 只读：待机时显示首个未满足条件，运行后改看 arm_last_stop。
 * gap[0..2] = 主手角 - 实臂角，依次对应 J2、J3、J4，单位 rad。 */
volatile struct {
    uint8_t ready, active;
    arm_stop_cause_t cause;
    uint8_t joint;
    fp32 gap[3];
} arm_ready_diag;

static void arm_show_ready(arm_stop_cause_t cause, uint8_t joint)
{
    uint8_t i;
    arm_ready_diag.ready = arm_ready;
    arm_ready_diag.active = enabled;
    arm_ready_diag.joint = joint;
    for (i = 0; i < 3; i++)
        arm_ready_diag.gap[i] = hand_angle[i] - axes[i]->relative_angle;
    arm_ready_diag.cause = cause;
}

static uint8_t arm_reject(arm_stop_cause_t cause, uint8_t joint, uint32_t now)
{
    if (!enabled) arm_show_ready(cause, joint);
    if (enabled)
    {
        arm_last_stop.joint = joint;
        arm_last_stop.following = tracking;
        arm_last_stop.tick_ms = now;
        arm_last_stop.since_enable_ms = now - enable_ms;
        arm_last_stop.queue_count = can1_tx_buf.count;
        if (joint >= 2U && joint <= 4U)
        {
            const DM_Motor_t *m = axes[joint - 2U];
            const DMMotor_measure_t *fb = m->arm_motor_measure;
            arm_last_stop.feedback_age_ms = now - fb->rx_ms;
            arm_last_stop.status = fb->err;
            arm_last_stop.actual = m->relative_angle;
            arm_last_stop.target = m->relative_angle_set;
            arm_last_stop.hand = hand_angle[joint - 2U];
            arm_last_stop.velocity = fb->vel;
            arm_last_stop.torque = fb->tor;
            arm_last_stop.mos = fb->T_Mos;
            arm_last_stop.rotor = fb->T_Rotor;
        }
        arm_last_stop.cause = cause;
    }
    return 0U;
}

static void arm_off(void)
{
    uint8_t i;
    arm_enable = arm_ready = enabled = tracking = 0U;
    arm_show_ready(STOP_NONE, 0U);
    CAN_RingBuf_Clear(&can1_tx_buf);
    for (i = 1; i <= 5; i++) DMM_disable_motor_mode(i, MIT_MODE);
}

static void get_arm_control_data(arm_control_t *get_data)
{
    /* DMA_CAN 已经发有符号多圈计数。插线时不能再次把当前姿态清零。 */
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    local_ctrl.joint_data = get_data->arm_ctrl->joint_data;
    link_ok = arm_ctrl_is_online() && arm_good_frames >= 3U;
    link_epoch = arm_link_epoch;
    __set_PRIMASK(irq);
    joint_angle_set.joint1_angle = 0;
    hand_angle[0] = joint_angle_set.joint2_angle =
        (int16_t)local_ctrl.joint_data.joint2_ecd * MOTOR_ECD_TO_RAD;
    hand_angle[1] = joint_angle_set.joint3_angle =
        -(int16_t)local_ctrl.joint_data.joint1_ecd * MOTOR_ECD_TO_RAD;
    hand_angle[2] = joint_angle_set.joint4_angle =
        ((int16_t)local_ctrl.joint_data.joint3_ecd - ARM_HAND4_ZERO) * MOTOR_ECD_TO_RAD;
}

/* 精简门禁：只保留链路健康与安全边界；不再因跟随误差/速度/姿态对齐/帧序号直接失能。 */
static uint8_t arm_inputs_ok(uint32_t now)
{
    uint8_t i;
    if (!link_ok) return arm_reject(STOP_HAND, 0, now);
    if (arm_behaviour != ARM_CUSTOM_ANGLE) return arm_reject(STOP_MODE, 0, now);
    if (enabled && link_epoch != accepted_epoch) accepted_epoch = link_epoch;  /* 序号跳变只更新，不失能；离线由 STOP_HAND 覆盖 */
    if (g_dm_j3_diag.latched_fault) return arm_reject(STOP_J3_DRIVER, 3, now);
    for (i = 0; i < 3; i++)
    {
        DM_Motor_t *m = axes[i];
        const DMMotor_measure_t *fb = m->arm_motor_measure;
        fp32 q = m->relative_angle;
        /* J2、J3 的零点就在挡块，静止时允许从零端向内起步。 */
        fp32 low = i == 1U ? -0.005f : m->min_relative_angle;
        fp32 high = i == 0U ? 0.005f : m->max_relative_angle;
        const uint8_t joint = i + 2U;
        if (fb->id != joint) return arm_reject(STOP_CAN_ID, joint, now);
        if (now - fb->rx_ms > (tracking ? 50U : 100U)) return arm_reject(STOP_CAN_TIMEOUT, joint, now);
        if (fb->err > 1U || (tracking && fb->err != 1U) || (!enabled && fb->err != 0U))
            return arm_reject(STOP_MOTOR, joint, now);
        if (!(q >= low && q <= high)) return arm_reject(STOP_LIMIT, joint, now);
        if (fb->T_Mos >= 55 || fb->T_Rotor >= 55) return arm_reject(STOP_TEMP, joint, now);
        if (!(fabsf(fb->tor) < 2.0f)) return arm_reject(STOP_TORQUE, joint, now);
    }
    return 1U;
}

static void arm_cycle(void)
{
    static uint32_t last_poll, last_cycle;
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - last_cycle;
    uint8_t i;
    fp32 gain;
    last_cycle = now;
    arm_set_mode(&arm_control);
    arm_mode_change_control_transit(&arm_control);
    Arm_feedback_update(&arm_control);
    get_arm_control_data(&arm_control);

    if (now - last_poll >= 20U)
    {
        last_poll = now;
        for (i = 0; i < 3; i++)
        {
            const DMMotor_measure_t *fb = axes[i]->arm_motor_measure;
            if (!enabled && fb->err == 1U) DMM_disable_motor_mode(i+2U, MIT_MODE);
            if (!tracking || now - fb->rx_ms >= 10U) read_motor_ctrl_fbdata(i+2U);
        }
    }
    if (!enabled) arm_show_ready(STOP_NONE, 0U);
    if (!arm_inputs_ok(now) || (enabled && (arm_enable != 1U || dt > 30U)) ||
        can1_tx_buf.count > 24U)
    {
        if (enabled)
        {
            if (arm_last_stop.cause == STOP_NONE)
                arm_reject(arm_enable != 1U ? STOP_COMMAND : (dt > 30U ? STOP_TASK_DELAY : STOP_QUEUE), 0, now);
            arm_last_stop.cycle_ms = dt;
            arm_off();
        }
        else
        {
            arm_ready_diag.ready = 0U;
            if (arm_ready_diag.cause == STOP_NONE) arm_ready_diag.cause = STOP_QUEUE;
        }
        arm_ready = arm_enable = 0U;
        return;
    }
    if (!enabled)
    {
        /* 前置条件已全部满足（arm_ready=1 的含义）：直接使能并进入控制，
           不再要求手动写 arm_enable=1 的二次握手。 */
        arm_ready = 1U;
        arm_enable = 1U;
        accepted_epoch = link_epoch;
        memset((void *)&arm_last_stop, 0, sizeof(arm_last_stop));
        enabled = 1U;
        arm_show_ready(STOP_NONE, 0U);
        enable_ms = now;
        for (i = 2; i <= 4; i++) DMM_enable_motor_mode(i, MIT_MODE);
        return;
    }
    if (!tracking)
    {
        for (i = 0; i < 3; i++)
        {
            const DMMotor_measure_t *fb = axes[i]->arm_motor_measure;
            if (fb->err != 1U || now - fb->rx_ms >= now - enable_ms ||
                now - fb->rx_ms > 50U) break;
        }
        if (now - enable_ms >= 150U)
        {
            arm_reject(STOP_ENABLE_TIMEOUT, i < 3U ? i + 2U : 0U, now);
            arm_off();
            return;
        }
        if (i < 3U) return;
        for (i = 0; i < 3; i++) axes[i]->relative_angle_set = axes[i]->relative_angle;
        ramp_ms = now;
        tracking = 1U;
    }
    else if (dt >= 2U)
    {
        arm_set_control(&arm_control);
    }
    arm_control_loop(&arm_control);
    j2_can_set_current = arm_control.arm_j2_motor.given_current;
    j3_can_set_current = arm_control.arm_j3_motor.given_current;
    j4_can_set_current = arm_control.arm_j4_motor.given_current;
    gain = now - ramp_ms >= ARM_RAMP_MS ? 1.0f : (float)(now - ramp_ms) / ARM_RAMP_MS;
    /* 取消固定力矩前馈，第一帧位置等于反馈，刚度和阻尼从零缓升。 */
    DMM_mit_ctrl(CAN_joint2_MOTOR_ID, j2_can_set_current, 0, gain*JOINT2_CONTORL_KP, gain*JOINT2_CONTORL_KD, 0);
    DMM_mit_ctrl(CAN_joint3_MOTOR_ID, j3_can_set_current, 0, gain*JOINT3_CONTORL_KP, gain*JOINT3_CONTORL_KD, 0);
    DMM_mit_ctrl(CAN_joint4_MOTOR_ID, j4_can_set_current, 0, gain*JOINT4_CONTORL_KP, gain*JOINT4_CONTORL_KD, 0);
}

void arm_task(void const *pvParameters)
{
    (void)pvParameters;
    arm_offset_init(&arm_control);
    arm_init(&arm_control);
    arm_off();
    while (1)
    {
        arm_cycle();
        vTaskDelay(pdMS_TO_TICKS(ARM_CONTROL_TIME_MS));
    }
}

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
	
	  //上电记录输出轴位置作为电机偏移
	  //fp32 joint1_init_rad=-0.0036239624;
    init->arm_j1_motor.offset_rad = -0.0036239624;
    init->arm_j1_motor.max_relative_angle = PI;
    init->arm_j1_motor.min_relative_angle = -PI;//正反移动180度
//    fp32 joint2_init_rad=0.0f;
//	 fp32 joint3_init_rad=0.0f;
    init->arm_j2_motor.offset_rad = JOINT2_ZERO_RAD;
    init->arm_j2_motor.min_relative_angle = JOINT2_MIN_RAD + ARM_MARGIN_RAD;
    init->arm_j2_motor.max_relative_angle = JOINT2_MAX_RAD - ARM_MARGIN_RAD;
    init->arm_j3_motor.offset_rad = JOINT3_ZERO_RAD;
    init->arm_j3_motor.min_relative_angle = JOINT3_MIN_RAD + ARM_MARGIN_RAD;
    init->arm_j3_motor.max_relative_angle = JOINT3_MAX_RAD - ARM_MARGIN_RAD;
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
    fp32 low, high, goal, prev;
    (void)joint_angle;
    if (!arm_motor || arm_behaviour != ARM_CUSTOM_ANGLE) return;
    low = arm_motor->min_relative_angle;
    high = arm_motor->max_relative_angle;
    prev = arm_motor->relative_angle_set;
    if (arm_motor == &arm_control.arm_j2_motor)
    {
        goal = joint_angle_set.joint2_angle;
        if (prev > high) high = prev;  // 零端只向内，不主动追到软件限位
    }
    else if (arm_motor == &arm_control.arm_j3_motor)
    {
        goal = joint_angle_set.joint3_angle;
        if (prev < low) low = prev;
    }
    else if (arm_motor == &arm_control.arm_j4_motor)
        goal = joint_angle_set.joint4_angle;
    else return;  // 主手未接第四路，不驱动腰轴

    /* 只在「刚上线 / 初始化 / 主手瞬移」导致目标与主手差距大时缓慢过渡；
       追进 ARM_FREE_BAND_RAD 后进入正常跟随，直接给主手目标、不额外限速。 */
    goal = CLAMP(goal, low, high);
    if (fabsf(goal - prev) > ARM_FREE_BAND_RAD)
        arm_motor->relative_angle_set = prev + (goal > prev ? ARM_STEP_RAD : -ARM_STEP_RAD);
    else
        arm_motor->relative_angle_set = goal;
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

    //机械臂数据更新
#if JOINT1_TURN
    feedback_update->arm_j1_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j1_motor.arm_motor_measure->pos,feedback_update->arm_j1_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint1_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j1_motor.relative_angle = -(feedback_update->arm_j1_motor.arm_motor_measure->pos-feedback_update->arm_j1_motor.offset_rad);
#endif
    feedback_update->arm_j1_motor.motor_gyro = feedback_update->arm_j1_motor.arm_motor_measure->vel;

#if JOINT2_TURN
    feedback_update->arm_j2_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j2_motor.arm_motor_measure->pos,feedback_update->arm_j2_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint2_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j2_motor.relative_angle = -(feedback_update->arm_j2_motor.arm_motor_measure->pos-feedback_update->arm_j2_motor.offset_rad);
#endif
    feedback_update->arm_j2_motor.motor_gyro = feedback_update->arm_j2_motor.arm_motor_measure->vel;

#if JOINT3_TURN > 0
    feedback_update->arm_j3_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j3_motor.arm_motor_measure->pos,feedback_update->arm_j3_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint3_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j3_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->arm_j3_motor.arm_motor_measure->pos,feedback_update->arm_j3_motor.offset_rad);
#endif
    feedback_update->arm_j3_motor.motor_gyro = feedback_update->arm_j3_motor.arm_motor_measure->vel;

#if JOINT4_TURN
    feedback_update->arm_j4_motor.relative_angle =motor_ecd_to_angle_change(feedback_update->arm_j4_motor.arm_motor_measure->pos,feedback_update->arm_j4_motor.offset_rad);
    //printf("offset_rad=%f\n",feedback_update->arm_joint4_motor.arm_motor_measure->pos);
#else
    feedback_update->arm_j4_motor.relative_angle = -(feedback_update->arm_j4_motor.arm_motor_measure->pos-feedback_update->arm_j4_motor.offset_rad);
#endif
    feedback_update->arm_j4_motor.motor_gyro = feedback_update->arm_j4_motor.arm_motor_measure->vel;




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


