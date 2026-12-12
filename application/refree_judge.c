#include "refree_judge.h"
#include "usart.h"
#include "string.h"
#include "bsp_arm_refree.h"
#include "refree_judge.h"
#include "judge_task.h"
#include "arm_control.h"          // 包含 ARM_ctrl_t 定义
extern ARM_ctrl_t arm_ctrl;       // 引用全局机械臂控制变量
extern UART_HandleTypeDef huart6;//裁判系统的串口使用；
extern DMA_HandleTypeDef hdma_usart6_rx;
static void judge_check(judge_sensor_t* judge);
static void judge_heart_beat(judge_sensor_t* judge);

void judge_parse_buffer(void);
// 统一帧解析函数（处理一帧完整数据）
void judge_parse_frame(uint8_t *frame, uint16_t frame_len);

//void extract_arm_control_data(ext_custom_robot_data_t* robot_data);
extern uint16_t jbus_rx_len;
extern uint8_t jbus_rx_buffer[];
//NOTOS_typedef notos_t;使用的帧头和包；


// 裁判系统信息  //最大一次接收两百字节
judge_info_t 	judge_sensor_info =
{
    .offline_max_cnt = 200,
};
judge_sensor_t	judge_sensor =
{
    .info = &judge_sensor_info,
    .init = judge_init,
    .update = judge_update,
    .check = judge_check,
    .heart_beat = judge_heart_beat,
    .work_state = DEV_OFFLINE,
    .id = DEV_ID_JUDJE	,
};

uint8_t JOF=0;
uint16_t num;

static void judge_check(judge_sensor_t* judge_sen) // 裁判系统接收检查
{
    judge_info_t* judge_info = judge_sen->info;
    if(judge_sen->work_state == DEV_OFFLINE)
    {
//        judge_info->power_heat_update = false;
    }
}


static void handle_custom_robot_data(uint8_t *data_seg)
{
    // 进入临界区，防止与 Arm_Task 冲突
    taskENTER_CRITICAL();
    arm_ctrl.joint_data.joint1_ecd = (data_seg[0] << 8) | data_seg[1];
    arm_ctrl.joint_data.joint2_ecd = (data_seg[2] << 8) | data_seg[3];
    arm_ctrl.joint_data.joint3_ecd = (data_seg[4] << 8) | data_seg[5];
    arm_ctrl.joint_data.joint4_ecd = (data_seg[6] << 8) | data_seg[7];
    arm_ctrl.joint_data.JIAzhuan_state = (data_seg[8] << 8) | data_seg[9];
    arm_ctrl.joint_data.arm_reset = (data_seg[10] << 8) | data_seg[11];
    taskEXIT_CRITICAL();

}

static void judge_heart_beat(judge_sensor_t* judge_sen)
{
    judge_info_t* judge_info = judge_sen->info;

    judge_info->offline_cnt++;
    if(judge_info->offline_cnt > judge_info->offline_max_cnt)
    {
        judge_info->offline_cnt = judge_info->offline_max_cnt;
        judge_sen->work_state = DEV_OFFLINE;
    }
    else
    {
        /* 离线->在线 */
        if(judge_sen->work_state == DEV_OFFLINE)
            judge_sen->work_state = DEV_ONLINE;
    }
}




#define JUDGE_FRAME_HEADER		(0xA5)
/* 帧字节偏移 */
typedef enum
{
    FRAME_HEADER	= 0,
    CMD_ID			  = 5,
    DATA_SEG		  = 7
} Judge_Frame_Offset_t;

/* 帧头字节偏移 */
typedef enum
{
    J_SOF			  = 0,
    DATA_LENGTH	= 1,
    SEQ			    = 3,
    J_CRC8		  = 4
} Judge_Frame_Header_Offset_t;


// 各字节偏移
typedef enum
{
    LEN_FRAME_HEAD 	= 5,	// 帧头长度
    LEN_CMD_ID 		  = 2,  // 命令码长度
    LEN_FRAME_TAIL 	= 2,	// 帧尾CRC16

    // 0x000x
    LEN_GAME_STATUS 				= 11,
    LEN_GAME_RESULT 				= 1,
    LEN_GAME_ROBOT_HP 			= 32,

    // 0x010x
    LEN_EVENT_DATA					      = 4,
    LEN_SUPPLY_PROJECTILE_ACTION	= 4,
    LEN_REFEREE_WARNING				    = 3,
    LEN_DART_STATUS			  = 3,

    // 0x020x
    LEN_GAME_ROBOT_STATUS			= 13,
    LEN_POWER_HEAT_DATA 			= 16,
    LEN_GAME_ROBOT_POS				= 16,
    LEN_BUFF		 				      = 6,
    LEN_AERIAL_ROBOT_ENERGY 	= 2,
    LEN_ROBOT_HURT					  = 1,
    LEN_SHOOT_DATA					  = 7,
    LEN_BULLET_REMAINING	 		= 6,
    LEN_RFID_STATUS					  = 4,
	LEN_DATA_CLIENR_STATUS				= 6,
	LEN_GROUND_ROBOT_POS			= 40,
	LEN_RADAR_MARK_DATA				= 6,
	LEN_SENTRY_INFO				= 4,
	LEN_RADAR_INFO					= 1,
	
	//0x030x
    LEN_COMMUNICATION							= 128,
    LEN_CUSTOM_ROBOT_DATA                 = 30,//自定义控制器的字节长度
    LEN_ROBOT_COMMAND                = 15,
    LEN_REMOTE_CONTROL_COMMAND        = 12,
    LEN_MAP_ROBOT_DATA                  = 10,
    LEN_CUSTOM_CLIENT_DATA              = 8,
    LEN_MAP_DATA                    = 103,
    LEN_CUSTOM_INFO                    = 34,
} Judge_Data_Length_t;


uint8_t jbus_rx_buffer[200];
uint32_t jbus_rx_buffer_add;

void judge_init(judge_sensor_t* judge)    
{
    // 初始化为离线状态
    judge->info->offline_cnt = judge->info->offline_max_cnt + 1;
    judge->work_state = DEV_OFFLINE;
}



Judge_ControlMsg_t msg;

/**
 * @brief 从 jbus_rx_buffer 中提取完整帧并解析
 * 该函数应在 Judge_Task 中周期性调用
 *///将内容完整帧的接收
void judge_update(void)
{
    if (jbus_rx_len == 0) return;

    uint16_t remain_len = jbus_rx_len;
    uint8_t *p = jbus_rx_buffer;
    
    while (remain_len > 0) {
        if (p[0] == 0xA5) {
            // 检查帧头长度
            if (remain_len < LEN_FRAME_HEAD) break;  // 不足帧头，等待后续数据

            // 校验帧头 CRC8
            if (Verify_CRC8_Check_Sum(p, LEN_FRAME_HEAD)) {
                std_frame_header_t *header = (std_frame_header_t *)p;
                uint16_t frame_len = LEN_FRAME_HEAD + LEN_CMD_ID + header->data_length + LEN_FRAME_TAIL;

                if (remain_len >= frame_len) {
                    // 校验整帧 CRC16
                    if (Verify_CRC16_Check_Sum(p, frame_len)) {
                        judge_parse_frame(p, frame_len);
                        p += frame_len;
                        remain_len -= frame_len;
                        continue;  // 继续处理下一帧
                    } else {
                        // CRC16 错误，跳过当前帧的第一个字节
                        p++;
                        remain_len--;
                        continue;
                    }
                } else {
                    // 剩余数据不足一帧，跳出循环等待后续数据
                    break;
                }
            } else {
                // 帧头 CRC8 错误，跳过第一个字节
                p++;
                remain_len--;
                continue;
            }
        } else {
            // 未识别帧头，跳过
            p++;
            remain_len--;
        }
    }

    // 将未处理的剩余数据移到缓冲区开头
    if (remain_len > 0 && p != jbus_rx_buffer) {
        memmove(jbus_rx_buffer, p, remain_len);
    }
    jbus_rx_len = remain_len;
}

//将接收到的内容解析
/**
 * @brief 解析一帧完整数据（可能是新帧或旧帧）
 * @param frame 帧数据起始指针（包含帧头）
 * @param frame_len 帧总长度（字节）
 */
void judge_parse_frame(uint8_t *frame, uint16_t frame_len)
{


    if (frame[0] != 0xA5) return;

    std_frame_header_t *header = (std_frame_header_t *)frame;
    uint16_t cmd_id = (frame[CMD_ID + 1] << 8) | frame[CMD_ID];//取出密令码方便对应相对的数据取出；
    uint8_t *data_seg = frame + DATA_SEG;

    // 更新心跳和在线状态
    judge_sensor_info.offline_cnt = 0;
    judge_sensor.work_state = DEV_ONLINE;

    switch (cmd_id) {
    case ID_GAME_STATUS:
        memcpy(&judge_sensor_info.GameStatus, data_seg, LEN_GAME_STATUS);
        break;
    case ID_GAME_RESULT:
        memcpy(&judge_sensor_info.GameResult, data_seg, LEN_GAME_RESULT);
        break;
    case ID_GAME_ROBOT_HP:
        memcpy(&judge_sensor_info.GameRobotHP, data_seg, LEN_GAME_ROBOT_HP);
        break;
    case ID_EVENT_DATA:
        memcpy(&judge_sensor_info.EventData, data_seg, LEN_EVENT_DATA);
        break;
    case ID_SUPPLY_PROJECTILE_ACTION:
        memcpy(&judge_sensor_info.SupplyProjectileAction, data_seg, LEN_SUPPLY_PROJECTILE_ACTION);
        judge_sensor_info.supply_data_update = true;
        break;
    case ID_REFEREE_WARNING:
        memcpy(&judge_sensor_info.RefereeWarning, data_seg, LEN_REFEREE_WARNING);
        break;
    case ID_DART_STATUS:
        memcpy(&judge_sensor_info.DartStatus, data_seg, LEN_DART_STATUS);
        break;
    case ID_GAME_ROBOT_STATUS:
        memcpy(&judge_sensor_info.GameRobotStatus, data_seg, LEN_GAME_ROBOT_STATUS);
        break;
    case ID_POWER_HEAT_DATA:
        memcpy(&judge_sensor_info.PowerHeatData, data_seg, LEN_POWER_HEAT_DATA);
        judge_sensor_info.power_heat_update = true;
        break;
    case ID_GAME_ROBOT_POS:
        memcpy(&judge_sensor_info.GameRobotPos, data_seg, LEN_GAME_ROBOT_POS);
        break;
    case ID_BUFF:
        memcpy(&judge_sensor_info.Buff, data_seg, LEN_BUFF);
        break;
    case ID_AERIAL_ROBOT_ENERGY:
        memcpy(&judge_sensor_info.AerialRobotEnergy, data_seg, LEN_AERIAL_ROBOT_ENERGY);
        break;
    case ID_ROBOT_HURT:
        memcpy(&judge_sensor_info.RobotHurt, data_seg, LEN_ROBOT_HURT);
        judge_sensor_info.hurt_data_update = true;
        break;
    case ID_SHOOT_DATA:
        memcpy(&judge_sensor_info.ShootData, data_seg, LEN_SHOOT_DATA);
        judge_sensor_info.shoot_update = true;
        break;
    case ID_BULLET_REMAINING:
        memcpy(&judge_sensor_info.BulletRemaining, data_seg, LEN_BULLET_REMAINING);
        break;
    case ID_RFID_STATUS:
        memcpy(&judge_sensor_info.RfidStatus, data_seg, LEN_RFID_STATUS);
        break;
    case ID_DART_CLIENT_STATUS:
        memcpy(&judge_sensor_info.DartStatus, data_seg, LEN_DATA_CLIENR_STATUS);
        break;
    case ID_GROUND_ROBOT_POS:
        memcpy(&judge_sensor_info.GroundRobotPos, data_seg, LEN_GROUND_ROBOT_POS);
        break;
    case ID_RADAR_MARK_DATA:
        memcpy(&judge_sensor_info.RadarMarkData, data_seg, LEN_RADAR_MARK_DATA);
        break;
    case ID_SENTRY_INFO:
        memcpy(&judge_sensor_info.SentryInfo, data_seg, LEN_SENTRY_INFO);
        break;
    case ID_RADAR_INFO:
        memcpy(&judge_sensor_info.RadarInfo, data_seg, LEN_RADAR_INFO);
        break;
    case ID_COMMUNICATION:
        memcpy(&judge_sensor_info.AerialData, data_seg, LEN_COMMUNICATION);
        judge_sensor_info.communication_data_update = true;
        break;
    case ID_CUSTOM_ROBOT_DATA: {
       handle_custom_robot_data(data_seg);break;//自定义控制器的
    }
    case ID_ROBOT_COMMAND:
        memcpy(&judge_sensor_info.RobotCommand, data_seg, LEN_ROBOT_COMMAND);
        break;
    case ID_REMOTE_CONTROL_COMMAND://该遥控器代码已经被删除，没有这个命令码了
        memcpy(&judge_sensor_info.RemoteControlCommand, data_seg, LEN_REMOTE_CONTROL_COMMAND);
        break;
    case ID_MAP_ROBOT_DATA:
        memcpy(&judge_sensor_info.MapRobotData, data_seg, LEN_MAP_ROBOT_DATA);
        break;
    case ID_CUSTOM_CLIENT_DATA: 
        memcpy(&judge_sensor_info.CustomClientData, data_seg, LEN_CUSTOM_CLIENT_DATA);
        break;
    case ID_MAP_DATA:
        memcpy(&judge_sensor_info.MapData, data_seg, LEN_MAP_DATA);
        break;
    case ID_CUSTOM_INFO:
        memcpy(&judge_sensor_info.CustomInfo, data_seg, LEN_CUSTOM_INFO);
        break;
    default:
        break;
    }
}


