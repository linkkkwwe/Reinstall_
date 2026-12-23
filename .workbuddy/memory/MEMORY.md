# 项目长期笔记：遥控器控制机械臂（STM32F407 + FreeRTOS，Keil MDK）

## 工程与编译
- 工程 `MDK-ARM/can.uvprojx`（Target `can`），本工程源码 **GBK+CRLF**；参考副本 `D://robomaster资料//2026NOTOS_Engineering_robot-main//2026NOTOS_Engineering_Robot//` 为 UTF-8（直接 diff 乱码）。
- Keil 在 `E://keil`，Armcc V5.06。**完整 build log：`MDK-ARM/can/can.build_log.htm`**，报错贴不全时直接读它。
- 任务：arm_task / chassis_task / can_process_task / joint_task(夹爪) / Judge_Task / UI。
- 主要文件：application/Arm_task.c(.h)、arm_set_behaviour.c、DMMotor.c、DJIMotor.c、remote_control.c（**UTF-8**）、arm_control.c（UTF-8）、can_buffer.c、bsp_can.c、bsp_rc.c。

## 电机
- CAN1 达妙 5 台：J1 0x01、J2 0x02、J3 0x03、J4 0x04、夹爪 0x05。2026-11-24 换型：J1/J4=DM-J4310，J2/J3=DM-J4340，夹爪=4310（DMMotor.c 已改）。4310 PMAX=12.5rad，目标超 ±12.5 会回绕。
- CAN2 大疆 M3508×4（0x201–0x204 底盘轮）；M2006/0x205-206、CAN_cmd_j456 是死代码，不影响机械臂。
- DMM_mit_ctrl 的 vel 恒传 0（只作阻尼），arm_task 周期 2ms。无掉线保护（遥控器/电机/串口均无）。

## C 板硬件（开发板 RoboMaster C 型）
- 对外只有 3 路串口：**USART1(PA9/PB7)**（外壳丝印 UART2）、**USART6(PG14/PG9)**（丝印 UART1，裁判系统 115200）、**DBUS(UART3_RX PC11，板载反相三极管 Q10)**。COMM 口 Pin-A8 GND / B8 5V / C8 信号，与 PWM 口共用易插错。USART2/4/5 未引出只能飞线。
- 当前实际：USART1 921600 = 主手控制器 39B（0xA5+0x0302）；USART3 100000 8E1 = DR16/DT7 DBUS 18B（s[0]=bit6-7 左拨杆，s[1]=bit4-5 右拨杆）。两路独立可同接，**不要再插 VT03**（VT03 那路代码仍在，与 DBUS 同写 rc_ctrl）。

## 模式切换（arm_set_behaviour.c，右拨杆优先，键盘 B/R/X/Z 优先级更高）
- 右拨杆：上→ARM_CUSTOM_ANGLE(主手绝对式)、下→ARM_ZERO_FORCE(无力)；左拨杆：上→ARM_RELATIVE_ANGLE(遥控累加)、下→ARM_INIT_ANGLE。中位保持上次。默认档在行为层改（曾用 ARM_CUSTOM_ANGLE / ARM_ZERO_FORCE）。
- 夹爪 jiazhua_State.c：C/右自定义键=开，F/左自定义键=关。
- 进入 CUSTOM：有 ARM_ALIGN_GAP_RAD(11.0) 门禁 + ARM_CTRL_TIMEOUT_MS(500) 心跳 + custom_hold_latched/ custom_track_state 过渡期(CUSTOM_TARGET_SLEW 斜坡)，所以翻 DIR 或改限位要等"已跟随"才看得见。

## 主手端（D://mxproject//DMA_CAN，配套工程）
- `Usart_Send.c` 按 CAN ID 发 ecd1~4：**ID1=肘、ID2=肩、ID3=腕、ID4=腰**，`ecd=(pos-Zero)*4096/2π`，16 位补码大端。
- 车端 arm_control.c 命名 joint1_ecd..joint4_ecd 是**主手槽位号**；Arm_task.c raw_ecd={joint4,joint2,joint1,joint3} 重排成 腰/肩/肘/腕=J1/J2/J3/J4，**四路一一对应，不是错位**。刻度 4096/2π ↔ 2π/4096 互逆，不加 `*4.0f`。
- 主手中位有小偏置（J2 ecd≈82，非 0），故绝对式上电会把臂拉到固定姿态，属正常。
- `JIAzhuan_state`=Key_GetMode()、`arm_reset`=补零，只写不读。

## 限位/零点口径（反复踩的坑）
- JOINTx_MIN/MAX_RAD 与 CLAMP(:712-715) 全是 **relative_angle 刻度**，不是 pos：TURN=1（J1/J2/J4）rel=pos-offset；TURN=0（J3 镜像）rel=offset-pos。读限位看 .relative_angle，别拿 pos 直接填宏（曾致区间不含 0、夹端点、"一改限位就控不了"）。
- **限位方向只由 TURN 决定，改 JOINTx_DIR（主手符号）绝不能翻限位**；翻 J2 限位会放行超出端点 0.65rad。
- 切模式时 arm_mode_change_control_transit 把 relative_angle_set 重置为当前 relative_angle（防跳）。
- 当前 J2（2026-12-16 起，用户确认可用）：**零点取机械端点** JOINT2_POS_MAX_RAD=2.41874599，ZERO=该值，MAX=0，MIN=-3.5812931；生效 rel ∈ [-3.5413, -0.04]（不含 0，靠 0.04 余量保护端点），主手中位映射到 >0 → 被夹到 -0.04，只能单向走 3.54 rad。JOINT2_DIR=1。J1 ±(端点)+0.04 余量，J3 offset=-0.9768 限位 [-0.1064,4.6273]，J4 ±2π-0.188。
- **2026-12-21 已删除 `ARM_HAND4_ZERO 2350`**（用户要求去掉 J4 偏移）：`Arm_task.c:344` 现为 `joint_rad[3] = raw_ecd[3] * MOTOR_ECD_TO_RAD * joint_dir[3];`，J4（主手 ID3/joint3_ecd）不再额外减 2350 计数≈3.605rad；备份在 `.workbuddy/backup_20261221_j4zero/`。若主手端未自行减零点，J4 目标角会比原先大 3.605rad，留意 CUSTOM 门禁/软限位。

## 已排除的非 bug（勿再改）
- VT03 的 s[1] 恒 0 是协议本身单开关；《DT7&DR16 手册》附录与 18B 帧表矛盾，以帧表/本项目 remote_control.h 为准。
- Arm_custom_control()空函数；motor_gyro 死变量；MOTOR_ECD_TO_RAD=2π/4096 正确；`Src/main.c:120 arm_control_init()` 是有调用的（仅 memset 主手 arm_ctrl，不动 Arm_rc_ctrl；旧笔记误记为"被注释"）。
