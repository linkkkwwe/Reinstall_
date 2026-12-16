#include "chassic_task.h"
#include "CAN_receive.h"
#include "cmsis_os.h"
#include "pid.h"
#include "remote_control.h"
#include "CAN_receive.h"
#include "arm_math.h"
#include "chassic_behaviour.h"  
#include "Botton.h"
#include "Arm_task.h"
#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }

		//底盘运动数据
chassis_move_t chassis_move;

/* Keil 台架点动。cmd 为 ±1~±4（轮号及方向），0 请求清零。
 * 设定值固定，避免 Watch 任意写入电流、时长或速度上限。 */
#define CHASSIS_JOG_MS          200U
#define CHASSIS_JOG_RAW         400
#define CHASSIS_JOG_FB_MS       30U
#define CHASSIS_JOG_MAX_RPM     600
#define CHASSIS_JOG_START_RPM    30
#define CHASSIS_JOG_MAX_TEMP     55U
#define CHASSIS_JOG_TX_MS        10U

typedef enum
{
    CHASSIS_JOG_IDLE = 0, CHASSIS_JOG_RUNNING, CHASSIS_JOG_DONE,
    CHASSIS_JOG_BAD_CMD, CHASSIS_JOG_RC_ONLINE, CHASSIS_JOG_DEBUG_OFF,
    CHASSIS_JOG_ARM_BUSY, CHASSIS_JOG_FEEDBACK, CHASSIS_JOG_SPEED,
    CHASSIS_JOG_TEMP, CHASSIS_JOG_CAN_ERROR, CHASSIS_JOG_CANCELLED
} chassis_jog_result_e;

static RC_ctrl_t chassis_rc;
extern CAN_HandleTypeDef hcan1, hcan2;

volatile struct
{
    int32_t cmd;               // 唯一的写入入口
    int32_t active_cmd;
    int16_t rpm;
    uint16_t left_ms;
    chassis_jog_result_e result;
} chassis_jog;

static uint32_t chassis_jog_started_ms, chassis_jog_tx_ms, chassis_jog_mailbox;

static void chassis_jog_stop(chassis_jog_result_e result)
{
    chassis_jog.cmd = chassis_jog.active_cmd = 0;
    chassis_jog.left_ms = 0U;
    chassis_jog.result = result;
    if (chassis_jog_mailbox && !CAN_CancelChassisJog(chassis_jog_mailbox))
        chassis_jog.result = CHASSIS_JOG_CAN_ERROR;
    CAN_cmd_chassis(0, 0, 0, 0);
}

static uint8_t chassis_jog_arm_busy(void)
{
#if ARM_KEIL_ACTIVE
    if (arm_diag.keil_cmd != 0U) return 1U;
#endif
    return arm_diag.state == ARM_ENABLING || arm_diag.state == ARM_HOLD ||
           arm_diag.state == ARM_TRACK;
}

/* 仅在没有在线遥控器时调用，所有退出路径都发零电流。 */
static void chassis_jog_poll(uint32_t now)
{
    int32_t cmd = chassis_jog.cmd;
    int32_t active = chassis_jog.active_cmd;
    uint8_t wheel, temp;
    int16_t rpm, speed_limit, output[4] = {0};
    uint8_t pending = CAN_ChassisJogPending(chassis_jog_mailbox);
    if (!pending) chassis_jog_mailbox = 0U;
    if (!cmd && !active)
    {
        CAN_cmd_chassis(0, 0, 0, 0);
        return;
    }
    if (active && (!cmd || cmd != active))
        chassis_jog_stop(CHASSIS_JOG_CANCELLED);
    else if (cmd < -4 || cmd > 4)
        chassis_jog_stop(CHASSIS_JOG_BAD_CMD);
    else if (!(CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk))
        chassis_jog_stop(CHASSIS_JOG_DEBUG_OFF);
    else if (chassis_jog_arm_busy())
        chassis_jog_stop(CHASSIS_JOG_ARM_BUSY);
    else if ((CHASSIS_CAN.Instance->ESR & (CAN_ESR_BOFF | CAN_ESR_EPVF)) ||
             (pending && (!active || now - chassis_jog_tx_ms >= CHASSIS_JOG_TX_MS)))
        chassis_jog_stop(CHASSIS_JOG_CAN_ERROR);
    else if (active && now - chassis_jog_started_ms >= CHASSIS_JOG_MS)
        chassis_jog_stop(CHASSIS_JOG_DONE);
    else
    {
        wheel = (uint8_t)((cmd < 0 ? -cmd : cmd) - 1);
        if (!CAN_ChassisGetFeedback(wheel, &rpm, &temp, CHASSIS_JOG_FB_MS))
        {
            chassis_jog_stop(CHASSIS_JOG_FEEDBACK);
            return;
        }
        chassis_jog.rpm = rpm;
        speed_limit = active ? CHASSIS_JOG_MAX_RPM : CHASSIS_JOG_START_RPM;
        if (rpm < -speed_limit || rpm > speed_limit)
        {
            chassis_jog_stop(CHASSIS_JOG_SPEED);
            return;
        }
        if (temp >= CHASSIS_JOG_MAX_TEMP)
        {
            chassis_jog_stop(CHASSIS_JOG_TEMP);
            return;
        }
        if (!active)
        {
            chassis_jog_started_ms = now;
            chassis_jog.active_cmd = cmd;
        }
        chassis_jog.result = CHASSIS_JOG_RUNNING;
        chassis_jog.left_ms = (uint16_t)(CHASSIS_JOG_MS - (now - chassis_jog_started_ms));
        if (pending) return;   // 同时最多一个待发的非零点动帧
        output[wheel] = cmd < 0 ? -CHASSIS_JOG_RAW : CHASSIS_JOG_RAW;
        if (!CAN_TryChassisCurrent(output, &chassis_jog_mailbox))
            chassis_jog_stop(CHASSIS_JOG_CAN_ERROR);
        else
            chassis_jog_tx_ms = now;
    }
}

		
void chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set, chassis_move_t *chassis_move_rc_to_vector);
static void chassis_set_mode(chassis_move_t *chassis_move_mode);		
static void chassis_init(chassis_move_t *chassis_move_init);
static void chassis_feedback_update(chassis_move_t *chassis_move_update);
static void chassis_set_contorl(chassis_move_t *chassis_move_control);
static void chassis_control_loop(chassis_move_t *chassis_move_control_loop);
static void chassis_mode_change_control_transit(chassis_move_t *chassis_move_transit);		
/**
  * @brief          底盘任务，间隔 CHASSIS_CONTROL_TIME_MS 2ms
  * @param[in]      pvParameters: 空
  * @retval         none
  */
void chassis_task(void const *pvParameters)
{
	
    TickType_t next_tick;
    (void)pvParameters;
    vTaskDelay(CHASSIS_TASK_INIT_TIME);
    chassis_init(&chassis_move);
    chassis_move.chassis_RC = &chassis_rc;
    chassis_jog.cmd = 0;
    next_tick = xTaskGetTickCount();

    while (1)
    {
        const uint8_t rc_online = rc_get_snapshot(&chassis_rc, NULL);
        chassis_feedback_update(&chassis_move);
        if (!rc_online)
        {
            if (chassis_move.chassis_mode != CHASSIS_VECTOR_NO_FORCE)
            {
                uint8_t i;
                for (i = 0U; i < 4U; i++)
                    PID_clear(&chassis_move.motor_speed_pid[i]);
            }
            chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
            chassis_move.chassis_mode = CHASSIS_VECTOR_NO_FORCE;
            chassis_mode_change_control_transit(&chassis_move);
            chassis_set_contorl(&chassis_move);
            chassis_jog_poll(HAL_GetTick());
        }
        else if (chassis_jog.active_cmd)
        {
            /* 先结束旧的点动，再交给遥控器。 */
            chassis_jog_stop(CHASSIS_JOG_RC_ONLINE);
        }
        else
        {
            if (chassis_jog.cmd)
            {
                chassis_jog.cmd = 0;
                chassis_jog.result = CHASSIS_JOG_RC_ONLINE;
            }
            chassis_set_mode(&chassis_move);
            chassis_mode_change_control_transit(&chassis_move);
            chassis_set_contorl(&chassis_move);
            if (chassis_move.chassis_mode == CHASSIS_VECTOR_CONTROL)
            {
                chassis_control_loop(&chassis_move);
                CAN_cmd_chassis(chassis_move.motor_chassis[0].give_current,
                                chassis_move.motor_chassis[1].give_current,
                                chassis_move.motor_chassis[2].give_current,
                                chassis_move.motor_chassis[3].give_current);
            }
            else
                CAN_cmd_chassis(0, 0, 0, 0);
        }
        vTaskDelayUntil(&next_tick, pdMS_TO_TICKS(1));
    }
}

/**
  * @brief          初始化"chassis_move"变量，包括pid初始化， 遥控器指针初始化，3508底盘电机指针初始化，云台电机初始化，陀螺仪角度指针初始化
  * @param[out]     chassis_move_init:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_init(chassis_move_t *chassis_move_init)
{
    if (chassis_move_init == NULL)
    {
        return;
    }

    //chassis motor speed PID
    //底盘速度环pid值
		static fp32 motor_speed_pid1[3] = {M3505_MOTOR1_SPEED_PID_KP, M3505_MOTOR_SPEED_PID_KI, M3505_MOTOR_SPEED_PID_KD};
		static fp32 motor_speed_pid2[3] = {M3505_MOTOR2_SPEED_PID_KP, M3505_MOTOR_SPEED_PID_KI, M3505_MOTOR_SPEED_PID_KD};

	  static fp32 motor_speed_pid3[3] = {M3505_MOTOR3_SPEED_PID_KP, M3505_MOTOR_SPEED_PID_KI, M3505_MOTOR_SPEED_PID_KD};
		static fp32 motor_speed_pid4[3] = {M3505_MOTOR4_SPEED_PID_KP, M3505_MOTOR_SPEED_PID_KI, M3505_MOTOR_SPEED_PID_KD};
    //chassis angle PID
    //底盘角度pid值
    const static fp32 chassis_yaw_pid[3] = {CHASSIS_FOLLOW_GIMBAL_PID_KP, CHASSIS_FOLLOW_GIMBAL_PID_KI, CHASSIS_FOLLOW_GIMBAL_PID_KD};
    
    const static fp32 chassis_x_order_filter[1] = {CHASSIS_ACCEL_X_NUM};
    const static fp32 chassis_y_order_filter[1] = {CHASSIS_ACCEL_Y_NUM};
  //  uint8_t i;
     
    //in beginning， chassis mode is raw 
    //底盘开机状态为原始
    chassis_move_init->chassis_mode = CHASSIS_VECTOR_NO_FORCE;
    //get remote control point
    //获取遥控器指针
    chassis_move_init->chassis_RC = get_remote_control_point();
    //get gyro sensor euler angle point
    //获取陀螺仪姿态角指针
//    chassis_move_init->chassis_INS_angle = get_INS_angle_point();
    //get gimbal motor data point
    //获取云台电机数据指针
//    chassis_move_init->chassis_yaw_motor = get_yaw_motor_point();
//    chassis_move_init->chassis_pitch_motor = get_pitch_motor_point();
    
    //get chassis motor data point,  initialize motor speed PID
    //获取底盘电机数据指针，初始化PID 

			chassis_move_init->motor_chassis[0].chassis_motor_measure = get_chassis_motor_measure_point(0);
			PID_init(&chassis_move_init->motor_speed_pid[0], PID_POSITION, motor_speed_pid1, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_IOUT);

			chassis_move_init->motor_chassis[1].chassis_motor_measure = get_chassis_motor_measure_point(1);
			PID_init(&chassis_move_init->motor_speed_pid[1], PID_POSITION, motor_speed_pid2, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_IOUT);

			chassis_move_init->motor_chassis[2].chassis_motor_measure = get_chassis_motor_measure_point(2);
			PID_init(&chassis_move_init->motor_speed_pid[2], PID_POSITION, motor_speed_pid3, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_IOUT);

			chassis_move_init->motor_chassis[3].chassis_motor_measure = get_chassis_motor_measure_point(3);
			PID_init(&chassis_move_init->motor_speed_pid[3], PID_POSITION, motor_speed_pid4, M3505_MOTOR_SPEED_PID_MAX_OUT, M3505_MOTOR_SPEED_PID_MAX_IOUT);
 
    //initialize angle PID
    //初始化角度PID
    PID_init(&chassis_move_init->chassis_angle_pid, PID_POSITION, chassis_yaw_pid, CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT, CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT);
    
    //first order low-pass filter  replace ramp function
    //用一阶滤波代替斜波函数生成
    first_order_filter_init(&chassis_move_init->chassis_cmd_slow_set_vx, CHASSIS_CONTROL_TIME, chassis_x_order_filter);
    first_order_filter_init(&chassis_move_init->chassis_cmd_slow_set_vy, CHASSIS_CONTROL_TIME, chassis_y_order_filter);

    //max and min speed
    //最大 最小速度
    chassis_move_init->vx_max_speed = NORMAL_MAX_CHASSIS_SPEED_X;
    chassis_move_init->vx_min_speed = -NORMAL_MAX_CHASSIS_SPEED_X;

    chassis_move_init->vy_max_speed = NORMAL_MAX_CHASSIS_SPEED_Y;
    chassis_move_init->vy_min_speed = -NORMAL_MAX_CHASSIS_SPEED_Y;

    //update data
    //更新一下数据
    chassis_feedback_update(chassis_move_init);
}
		

static void chassis_set_mode(chassis_move_t *chassis_move_mode)
{
    if (chassis_move_mode == NULL)
    {
        return;
    }
    //in file "chassis_behaviour.c"
    chassic_behavior_mode_set(chassis_move_mode);
}

/**
  * @brief          底盘模式改变，有些参数需要改变，例如底盘控制yaw角度设定值应该变成当前底盘yaw角度
  * @param[out]     chassis_move_transit:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_mode_change_control_transit(chassis_move_t *chassis_move_transit)
{
    if (chassis_move_transit == NULL)
    {
        return;
    }

    if (chassis_move_transit->last_chassis_mode == chassis_move_transit->chassis_mode)
    {
        return;
    }



    chassis_move_transit->last_chassis_mode = chassis_move_transit->chassis_mode;

}



static void chassis_feedback_update(chassis_move_t *chassis_move_update)
{
    if (chassis_move_update == NULL)
    {
        return;
    }

    uint8_t i = 0;
    for (i = 0; i < 4; i++)
    {
        //update motor speed, accel is differential of speed PID
        //更新电机速度，加速度是速度的PID微分
        chassis_move_update->motor_chassis[i].speed = CHASSIS_MOTOR_RPM_TO_VECTOR_SEN * chassis_move_update->motor_chassis[i].chassis_motor_measure->speed_rpm;
        chassis_move_update->motor_chassis[i].accel = chassis_move_update->motor_speed_pid[i].Dbuf[0] * CHASSIS_CONTROL_FREQUENCE;
    }

    //calculate vertical speed, horizontal speed ,rotation speed, left hand rule 
    //更新底盘纵向速度 x， 平移速度y，旋转速度wz，坐标系为右手系
   chassis_move_update->vx = (-chassis_move_update->motor_chassis[0].speed + chassis_move_update->motor_chassis[1].speed + chassis_move_update->motor_chassis[2].speed - chassis_move_update->motor_chassis[3].speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_VX;
    chassis_move_update->vy = (-chassis_move_update->motor_chassis[0].speed - chassis_move_update->motor_chassis[1].speed + chassis_move_update->motor_chassis[2].speed + chassis_move_update->motor_chassis[3].speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_VY;
    chassis_move_update->wz = (-chassis_move_update->motor_chassis[0].speed - chassis_move_update->motor_chassis[1].speed - chassis_move_update->motor_chassis[2].speed - chassis_move_update->motor_chassis[3].speed) * MOTOR_SPEED_TO_CHASSIS_SPEED_WZ / MOTOR_DISTANCE_TO_CENTER;

		
		
   
}


/**
  * @brief          根据遥控器通道值，计算纵向和横移速度
  *                 
  * @param[out]     vx_set: 纵向速度指针
  * @param[out]     vy_set: 横向速度指针
  * @param[out]     chassis_move_rc_to_vector: "chassis_move" 变量指针
  * @retval         none
  */
void chassis_rc_to_control_vector(fp32 *vx_set, fp32 *vy_set, chassis_move_t *chassis_move_rc_to_vector)
{
    if (chassis_move_rc_to_vector == NULL || vx_set == NULL || vy_set == NULL)
    {
        return;
    }
    
   volatile int16_t vx_channel, vy_channel;
  volatile  fp32 vx_set_channel, vy_set_channel;
    //deadline, because some remote control need be calibrated,  the value of rocker is not zero in middle place,
    //死区限制，因为遥控器可能存在差异 摇杆在中间，其值不为0
    rc_deadband_limit(chassis_move_rc_to_vector->chassis_RC->rc.ch[CHASSIS_X_CHANNEL], vx_channel, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(chassis_move_rc_to_vector->chassis_RC->rc.ch[CHASSIS_Y_CHANNEL], vy_channel, CHASSIS_RC_DEADLINE);

    vx_set_channel = vx_channel * CHASSIS_VX_RC_SEN;
    vy_set_channel = vy_channel * -CHASSIS_VY_RC_SEN;

//    //keyboard set speed set-point
//    //键盘控制
    if (chassis_move_rc_to_vector->chassis_RC->key.v & KEY_PRESSED_OFFSET_W)
    {
        vx_set_channel = chassis_move_rc_to_vector->vx_max_speed;
    }
    else if (chassis_move_rc_to_vector->chassis_RC->key.v & KEY_PRESSED_OFFSET_S)
    {
        vx_set_channel = chassis_move_rc_to_vector->vx_min_speed;
    }

    if (chassis_move_rc_to_vector->chassis_RC->key.v & KEY_PRESSED_OFFSET_A)
    {
        vy_set_channel = chassis_move_rc_to_vector->vy_max_speed;
    }
    else if (chassis_move_rc_to_vector->chassis_RC->key.v & KEY_PRESSED_OFFSET_D)
    {
        vy_set_channel = chassis_move_rc_to_vector->vy_min_speed;
    }

    //first order low-pass replace ramp function, calculate chassis speed set-point to improve control performance
    //一阶低通滤波代替斜波作为底盘速度输入
    first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vx, vx_set_channel);
    first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vy, vy_set_channel);
    //stop command, need not slow change, set zero derectly
    //停止信号，不需要缓慢加速，直接减速到零
    if (vx_set_channel < CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN && vx_set_channel > -CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN)
    {
        chassis_move_rc_to_vector->chassis_cmd_slow_set_vx.out = 0.0f;
    }

    if (vy_set_channel < CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN && vy_set_channel > -CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN)
    {
        chassis_move_rc_to_vector->chassis_cmd_slow_set_vy.out = 0.0f;
    }

    *vx_set = chassis_move_rc_to_vector->chassis_cmd_slow_set_vx.out;
    *vy_set = chassis_move_rc_to_vector->chassis_cmd_slow_set_vy.out;
}
/**
  * @brief          set chassis control set-point, three movement control value is set by "chassis_behaviour_control_set".
  * @param[out]     chassis_move_update: "chassis_move" valiable point
  * @retval         none
  */
/**
  * @brief          设置底盘控制设置值, 三运动控制值是通过chassis_behaviour_control_set函数设置的
  * @param[out]     chassis_move_update:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_set_contorl(chassis_move_t *chassis_move_control)
{

    if (chassis_move_control == NULL)
    {
        return;
    }


    fp32 vx_set = 0.0f, vy_set = 0.0f, angle_set = 0.0f;
    //get three control set-point, 获取三个控制设置值
    chassis_behaviour_control_set(&vx_set, &vy_set, &angle_set, chassis_move_control);

    
    if (chassis_move_control->chassis_mode == CHASSIS_VECTOR_CONTROL)
    {
        //"angle_set" is rotation speed set-point
        //“angle_set” 是旋转速度控制
        chassis_move_control->wz_set = angle_set;
        chassis_move_control->vx_set = fp32_constrain(vx_set, chassis_move_control->vx_min_speed, chassis_move_control->vx_max_speed);
        chassis_move_control->vy_set = fp32_constrain(vy_set, chassis_move_control->vy_min_speed, chassis_move_control->vy_max_speed);
    }
    else if (chassis_move_control->chassis_mode == CHASSIS_VECTOR_NO_FORCE)
    {
        //in raw mode, set-point is sent to CAN bus
        //在原始模式，设置值是发送到CAN总线
        chassis_move_control->vx_set = 0.0;
        chassis_move_control->vy_set = 0.0;
        chassis_move_control->wz_set = 0.0;
        chassis_move_control->chassis_cmd_slow_set_vx.out = 0.0f;
        chassis_move_control->chassis_cmd_slow_set_vy.out = 0.0f;
    }
}

/**
  * @brief          four mecanum wheels speed is calculated by three param. 
  * @param[in]      vx_set: vertial speed
  * @param[in]      vy_set: horizontal speed
  * @param[in]      wz_set: rotation speed
  * @param[out]     wheel_speed: four mecanum wheels speed
  * @retval         none
  */
/**
  * @brief          四个麦轮速度是通过三个参数计算出来的
  * @param[in]      vx_set: 纵向速度
  * @param[in]      vy_set: 横向速度
  * @param[in]      wz_set: 旋转速度
  * @param[out]     wheel_speed: 四个麦轮速度
  * @retval         none
  */
static void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4])
{
    //because the gimbal is in front of chassis, when chassis rotates, wheel 0 and wheel 1 should be slower and wheel 2 and wheel 3 should be faster
    //旋转的时候， 由于云台靠前，所以是前面两轮 0 ，1 旋转的速度变慢， 后面两轮 2,3 旋转的速度变快
    wheel_speed[0] = -vx_set - vy_set + MOTOR_DISTANCE_TO_CENTER * wz_set;
    wheel_speed[1] = vx_set - vy_set +  MOTOR_DISTANCE_TO_CENTER * wz_set;
    wheel_speed[2] = vx_set + vy_set +  MOTOR_DISTANCE_TO_CENTER * wz_set;
    wheel_speed[3] = -vx_set + vy_set +  MOTOR_DISTANCE_TO_CENTER * wz_set;
	
	
//	  wheel_rpm[0] = vx_set - vy_set - vw_set * MOTOR_DISTANCE_TO_CENTER;
//   wheel_rpm[1] = -vx_set - vy_set - vw_set * MOTOR_DISTANCE_TO_CENTER;
//   wheel_rpm[2] = vx_set + vy_set - vw_set * MOTOR_DISTANCE_TO_CENTER;
//wheel_rpm[3] = -vx_set + vy_set - vw_set * MOTOR_DISTANCE_TO_CENTER;
}


/**
  * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
  * @param[out]     chassis_move_control_loop:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_control_loop(chassis_move_t *chassis_move_control_loop)
{
    fp32 max_vector = 0.0f, vector_rate = 0.0f;
    fp32 temp = 0.0f;
    fp32 wheel_speed[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    uint8_t i = 0;
		
    //mecanum wheel speed calculation
    //麦轮运动分解
    chassis_vector_to_mecanum_wheel_speed(chassis_move_control_loop->vx_set,
                                          chassis_move_control_loop->vy_set, 
																					chassis_move_control_loop->wz_set,
																					wheel_speed);

//    if (chassis_move_control_loop->chassis_mode == CHASSIS_VECTOR_RAW)
//    {
//        
//        for (i = 0; i < 4; i++)
//        {
//            chassis_move_control_loop->motor_chassis[i].give_current = (int16_t)(wheel_speed[i]);
//        }
//        //in raw mode, derectly return
//        //raw控制直接返回
//        return;
//    }

    //calculate the max speed in four wheels, limit the max speed
    //计算轮子控制最大速度，并限制其最大速度
    for (i = 0; i < 4; i++)
    {
        chassis_move_control_loop->motor_chassis[i].speed_set = wheel_speed[i];
        temp = fabs(chassis_move_control_loop->motor_chassis[i].speed_set);
        if (max_vector < temp)
        {
            max_vector = temp;
        }
    }

    if (max_vector > MAX_WHEEL_SPEED)
    {
        vector_rate = MAX_WHEEL_SPEED / max_vector;
        for (i = 0; i < 4; i++)
        {
            chassis_move_control_loop->motor_chassis[i].speed_set *= vector_rate;
        }
    }

    //calculate pid
    //计算pid
    for (i = 0; i < 4; i++)
    {
        PID_calc(&chassis_move_control_loop->motor_speed_pid[i], chassis_move_control_loop->motor_chassis[i].speed, chassis_move_control_loop->motor_chassis[i].speed_set);
    }

    //赋值电流值
    for (i = 0; i < 4; i++)
    {
        chassis_move_control_loop->motor_chassis[i].give_current = (int16_t)(chassis_move_control_loop->motor_speed_pid[i].out);
    }
}

