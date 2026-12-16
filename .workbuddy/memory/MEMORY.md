# 项目长期笔记：遥控器控制机械臂（STM32 + FreeRTOS）

- **参考副本（同一套代码的另一份，原版）**：`D:\robomaster资料\2026NOTOS_Engineering_robot-main\2026NOTOS_Engineering_Robot\`
  - 编码：副本 UTF-8，本工程 GBK。**直接 diff 会满屏乱码**，须按各自编码解码后再比，或剥离非 ASCII 只比代码层。
  - 用途：需要还原/核对原始写法时对照它。

## 编译排错入口
- **Keil 完整 build log：`MDK-ARM/can/can.build_log.htm`**（每次 Build/Rebuild 覆盖，含行号+代码片段+完整 warning 列表）。用户贴不全报错时直接读这个，别让他重贴。
- 工具链：**Keil 装在 `E:\keil`**（非 C 盘），Armcc V5.06 u5，工程 `MDK-ARM/can.uvprojx`，Target 名 `can`。本机没有可用命令行编译入口，只能人工复查 + 让用户在 IDE 里 Build。

## 电机清单（CAN1 = 达妙，CAN2 = 大疆）
实际在跑 9 台：
- CAN1 达妙 5 台：J1 DM-J4310-2EC(0x01)、J2 DM-J10010L-2EC(0x02)、J3 DM-J8009P-2EC(0x03)、J4 DM-6220(0x04)、夹爪 DM-J4310-2EC(0x05)
- **2026-11-24 换电机（用户口径，以实物为准）**：J1/J4=DM-J4310、**J2/J3=DM-J4340**（27Nm 扛臂自重）、夹爪=DM-J4310。DMMotor.c 参数表已按此改（J1/J4 V±30/T±10，J2/J3 V±45/T±27，夹爪 T±2），KP/KD 已按小臂缩放（旧值留注释）。寄存器须逐颗核对；offset 全部要重标；4310 PMAX=12.5 表示不了 ±4π。备份 .workbuddy/backup_20261124/
- CAN2 大疆 M3508 × 4（0x201–0x204，底盘轮）
- 死代码：M2006 × 2（0x205/0x206）在 DJIMotor.h 定义、CAN_cmd_j456 写好但全工程无调用，接收解析也无分支

## 关节推断位置（代码无 DH/URDF，按扭矩+限位推断，未与实物核对）
J1 底座回转(腰, ±4π 无机械限位) → J2 肩/大臂俯仰(T 50 最大, 限位 -4.3~-0.8) → J3 肘/小臂(T 30, 限位 3.0~7.0) → J4 腕末端回转(±4π) → 夹爪

## 关键代码位置
- 电机参数表：application/DMMotor.c（T_MAX/V_MAX）
- 关节限位：application/Arm_task.h:36-46
- 零位标定 offset：application/Arm_task.c arm_offset_init（J1 -0.0036 / J2 -0.9985 / J3 3.1004 / J4 -2.6968）
- 关节方向：Arm_task.c:171-176，JOINT4_DIR = -1，其余 +1
- 遥控通道（**2026-10-26 已改**）：arm_set_behaviour.h J1=ch2(左手上下)、J2=ch1(右前后)、J3=ch0(右左右)、J4=ch3(左手左右)，四个关节全部参与计算，去掉了 J3 对 J2 的 1/2 耦合。（改前：J1=通道5 越界、J4 无定义、*j1/*j4 被硬写 0）
- 底盘通道：chassic_behaviour.h:7/10，ch2=左上下(vx)、ch3=左左右(vy)、dial拨轮=wz；W/S/A/D 覆盖为固定速度，Q/E 为 ±2 旋转
- 遥控器硬件：VT03 图传模块串口协议 21 字节 0xA9 0x53，USART1 921600，RX=PB7 / TX=PA9（裁判系统在 USART6 PG14/PG9 115200）。**不需反相器**
- **开发板型号：RoboMaster C 型**。DBUS 接口 = **UART3_RX(PC11)**，**板载反相三极管 Q10(PMBT3904)**。引脚（C板手册）：**Pin-A8=GND、Pin-B8=5V、Pin-C8=DBUS 信号**，且**与 PWM 接口共用同一个连接器**（易插错）。DR16 供电 4–8.4V/145mA@5V，C 板 5V 兼容。UART1(PA9/PB7)=VT03，UART6(PG14/PG9)=裁判系统。
- **⚠️ C 板对外串口只有 3 路，不能再开新的**：手册 P10「开发板集成了 2 路 UART 接口」= **USART1(4-pin, PA9/PB7)** + **USART6(3-pin, PG14/PG9)**，外加 **1 路 DBUS(UART3_RX PC11，经反相器、只引出 RX)**。**USART2 的引脚组 PA2/PA3 与 PD5/PD6 均未引出**（IO 对照表里根本没有），「可配置 IO 接口」只有 I2C2(PF1/PF0)+SPI2(PB12~PB15)，无通用 GPIO 排针 → USART2/4/5 只能飞线焊 MCU 引脚。**DBUS 口也不能接普通 TTL 串口**（电平已反相）。另：外壳丝印 UART1 实为 STM32 的 **USART6**，丝印 UART2 实为 **USART1**。
- **DBUS(DT7/DR16) 驱动 2026-10-26 已补齐**：usart.c huart3 波特率 100000（8B+EVEN，与官方示例一致）、bsp_rc.c 新增 `RC_init_dbus()`、remote_control.h 新增 `DBUS_RX_BUF_NUM 36`/`DBUS_FRAME_LENGTH 18`、remote_control.c 新增 `dbus_rx_buf[2][36]`+`dbus_to_rc()`+`USART3_IRQHandler`（偶校验必须 `__HAL_UART_CLEAR_PEFLAG`）。**VT03 那路保留未删**——两路都会写 rc_ctrl，**禁止同时插两个遥控器**。
- DBUS 参数：100Kbps / 8 数据 / **偶校验** / 1 停止 / 18 字节 / 14ms / 通道 364-1024-1684。DR16 也带键鼠（DT7 经 USB 收选手端电脑键鼠转发）。⚠️ **《DT7&DR16 手册》附录示例代码自相矛盾**：附录把 s1/s2 取成 bit6-7 / bit4-5，与它自己的帧结构表（S1@bit44→字节5 的 bit4-5、S2@bit46→bit6-7）相反，**以帧结构表+步兵代码为准**（即 s[0]=bit4-5）。附录还只读 key 低 8 位，且键位只有 8 个、Q/E/Shift/Ctrl 顺序与现行 16 位定义不同——一律以本项目 remote_control.h 为准。
- 自定义键耦合：fn_1(左)=机械臂无力+底盘无力+夹爪闭合；fn_2(右)=底盘使能+机械臂遥控+夹爪张开。键盘 B/X 与之等价，G=底盘使能，C=夹爪开，F=夹爪关
- 速度：DMM_mit_ctrl 的 vel 参数恒传 0，MIT 内部 τ = kp·Δpos + kd·(0−vel) + tor_ff，速度仅作阻尼项；板子侧无速度环/前馈/限幅。arm_task 周期 2 tick = 2ms（configTICK_RATE_HZ=1000）
- 在线检测：仅裁判系统有（refree_judge.c offline_cnt / DEV_ONLINE）。电机侧无在线检测，chassic_task.c:49 只剩注释；CAN AutoBusOff=DISABLE 且无 HAL_CAN_ErrorCallback；遥控器无掉线检测

## 工程结构（STM32F407 + FreeRTOS，Keil 工程 MDK-ARM/can.uvprojx）
实际参与编译的用户源文件（其余如 JIA_zhua.c、Angle_to_Rad.c、Botton.c、DM4310*.c 均未加入工程）：
- bsp：bsp_can.c（滤波器+环形缓冲初始化）、bsp_rc.c（USART1 DMA 双缓冲）、bsp_usart.c、bsp_rc_arm.c（自定义控制器 DMA，当前未启用）、bsp_arm_refree.c（裁判系统 USART6 DMA）、bsp_tx_UI.c、Cacl_CRC.c、delay.c、can_buffer.c（CAN 收发环形缓冲+解析）
- Inc：dm_motor_drv.c（float_to_uint/uint_to_float）、dm_motor_ctrl.c
- application：remote_control.c/h（遥控器+裁判分帧，USART1_IRQHandler 实际在此定义）、arm_control.c/h（自定义控制器 39 字节协议，未启用）、Arm_task.c/h（机械臂主任务+标定+限位）、arm_set_behaviour.c/h（模式状态机）、DMMotor.c/h（达妙驱动）、DJIMotor.c/h（大疆驱动）、CAN_receive.c/h、jiazhua_State.c（夹爪任务，生效版）、chassic_task.c/h、chassic_behaviour.c/h、refree_judge.c、judge_task.c、refree_UI.c、UI_task.c
- components：pid.c、user_lib.c

任务（freertos.c）：arm_task(Realtime) / chassis_task(Realtime-1) / can_process_task(High) / joint_task(夹爪, Normal+1) / Judge_Task / UI 任务

## 遥控器型号：RoboMaster 图传模块 VT03 / VT13（非 DT7+DR16）
- 协议：21 字节、帧头 0xA9 0x53、波特率 921600（Src/usart.c:48）、8N1 无流控、CRC16/CCITT-FALSE（poly 0x1021，init 0xFFFF，小端）、每 14ms 一帧（≈71Hz）。通道范围 364/1024/1684。
- 字段含 wheel(拨轮)/trigger(扳机)/fn_1/fn_2(自定义左右键)/pause/mouse/key(16位) —— 键鼠是 VT03 独有，DR16 没有。
- **《DT7 & DR16 用户手册》在文档和手册里但与代码不符**（DBUS 100kbps、18 字节、电平反相、无 CRC、无键鼠、双拨杆），按它接线会收不到。
- key.v 的来源：选手电脑 RoboMaster Client 开放的键鼠数据，或遥控器实体键经客户端自定义映射。遥控器本身没有全键盘。
- 底盘只用 dial（拨轮）做旋转（chassic_behaviour.c:52），ch[0..3] 只被机械臂用。

## 关键链路
遥控器 VT03(USART1, 21字节 0xA9 0x53, 921600) → USART1_IRQHandler(remote_control.c) → rc_ctrl
裁判系统(USART6 或 USART1 的 0xA5 帧) → xJudgeFrameQueue → Judge_Task
arm_task: Arm_feedback_update → arm_set_mode(按键选 arm_behaviour) → get_arm_control_data → arm_set_control(增量+限位) → arm_control_loop(+offset) → DMM_mit_ctrl → CAN_Send_Enqueue → can_process_task 发送
CAN RX 中断 → 环形缓冲 → CAN_RxBuf_Process 解析 → Arm_feedback_update

## 模式切换（arm_set_behaviour.c Arm_behaviour_set，2026-10-26 已改为拨杆优先）
拨杆 s[0]：上=遥控累加、**中=无力（默认安全档）**、下=回初始姿态。键盘 B/X/R/Z 与 custom_l/custom_r 保留且优先级高于拨杆（DT7 下 custom 恒 0，键盘需开 RoboMaster Client 才有数据 → **不开电脑必须靠拨杆**）。VT03 下档位会错位：N=遥控、S=回零、C=无力（VT03 mode_sw 是 0/1/2）。
夹爪（jiazhua_State.c）：C/右自定义键=开，F/左自定义键=关，B=初始
**无遥控器掉线保护**：断电后 rc_ctrl 冻结在最后一帧，机械臂会按最后摇杆值继续累加 → 关机前必须先拨回中位。

## 已知可疑点
- ~~Arm_task.c get_arm_control_data 里 raw_ecd 映射错位~~ → **2026-12-16 已澄清不是错位，勿再当 bug 改**：主手端 `D:\mxproject\DMA_CAN\Core\Application\CAN_receive.h:60-65` 明确「主手实际装机：关节1=肘、关节2=肩、关节3=腕、关节4=腰」，`Usart_Send.c` 按 CAN ID 顺序发 ecd1~4=肘/肩/腕/腰；车端 `arm_control.c` 把它们命名为 `joint1_ecd..joint4_ecd`（名字指主手槽位，不是机械臂 J1~J4）。因此 `raw_ecd={joint4_ecd,joint2_ecd,joint1_ecd,joint3_ecd}` 恰好重排成 腰/肩/肘/腕 = J1/J2/J3/J4，四路一一对应、完全正确。刻度也配套：主手 `ecd=(pos-Zero_angle)*4096/2π`，车端 `joint_rad=ecd*(2π/4096)*DIR`，互逆，不需要参考副本老版的 `*4.0f`。
- main.c 里 arm_control_init() 被注释，自定义控制器（USART1 39字节 0x0302 协议）实际未启用；USART1 已被遥控器+裁判系统占用
- Arm_custom_control() 是空函数（全 0），ARM_CUSTOM_ANGLE 模式目前不会动
- ~~remote_control.c 里 rc->rc.s[1] 硬编码为 0~~ → **已确认不是 bug**：VT03 协议只有一个挡位开关 mode_sw（C=0/N=1/S=2），本来就没有第二拨杆。但 RC_SW_UP=1/MID=3/DOWN=2（remote_control.h:23-25）是大疆步兵旧值，与 VT03 的 0/1/2 对不上，目前无人使用不发作
- **【重要】motor_ecd_to_angle_change 类型不匹配（Arm_task.c:704）**：形参 uint16_t，实参是 pos(float rad) 与 offset_rad(fp32)。float→uint16_t 隐式截断（小数丢光、负数饱和为 0），relative_angle 恒≈0。根因是把大疆编码器的 ecd 换算逻辑套在已达妙解码过的 float rad 上。
- **relative_angle 的真实用途**：全工程只有两处读取——arm_init:313-316（上电初始化 relative_angle_set）和 arm_mode_change_control_transit:753-803（每次切进 INIT / ENCONDE 模式的那一帧，把 relative_angle_set 重设为当前 relative_angle，实现 bumpless transfer 防跳变）。因上述 bug，每次按 R / X 键切模式，目标都被设成 0，电机会猛跳。注意 ARM_MOTOR_CONTROL 模式没有 transit 分支。
- motor_gyro（Arm_task.c:652/664/676/688）只写不读，是死变量。
- arm_task 里 arm_mode_change_control_transit 排在 Arm_feedback_update 之前，用的是上一周期的 relative_angle（差一个 2ms 周期，影响极小但严格说顺序应调换）。
- MOTOR_ECD_TO_RAD 定义为 PI/8096（Arm_task.h:30），疑似笔误（2π/8192 才对应 8192 线编码器）。
- Arm_task.c:674 J3 的 #else 分支写成 -motor_ecd_to_angle_change(...)，而 J1/J2/J4 的 #else 分支写 -(pos-offset)，四处不一致。**但按 TURN 宏（Arm_task.h:17-20，J1/J2/J4=1、J3=0）编译后：J1/J2/J4 走 `#if` 分支调用该函数，J3 走 `#else` 带负号调用 → 四个关节实际全都在调用这个坏函数**；那些 `-(pos-offset)` 写法在未命中的分支里全是死代码。后果：叠加 704 行 uint16 形参 bug 后四路 relative_angle 全坏——J1/J2/J4 的 pos/offset 都是 <1 或负数，截断后全为 0 → 恒 0；J3 的 offset=3.1004 是唯一 >1 的正数 → 截断成 3 → 得到恒定非零垃圾值（≈±0.00116）。
- DM_joint_relative_angle_control 里 current_set = ±relative_angle_set（按 JOINTx_TURN 取号），最终 given_current 直接作为 DMM_mit_ctrl 的目标位置发给电机。
- JIA_zhua.c 与 jiazhua_State.c 都定义 joint_task，只有后者在工程里

## 2026-12-16 当前实物配置更新（以此为准，不删改上文 VT03 时代的记录）
- 用户确认当前用的是 **DR16/DT7 走 DBUS(USART3)**，不是 VT03。上文 46 行"遥控器型号：VT03 / VT13（非 DT7+DR16）"与 28/54/60/68 行以 VT03 为前提的描述属早期状态。
- remote_control.c 是 **UTF-8** 编码（按 GBK 读中文会乱码）。:163 注释"实机核对"确认 **s[0]=左拨杆(bit6-7)、s[1]=右拨杆(bit4-5)**；DBUS 值 1/3/2 = 上/中/下，与 RC_SW_UP/MID/DOWN 完全配套。
- 模式切换：右拨杆上→ARM_CUSTOM_ANGLE(自定义控制器)、下→ARM_ZERO_FORCE；左拨杆上→ARM_RELATIVE_ANGLE、下→ARM_INIT_ANGLE；中位不命中保持上次；按键 B/R/X/Z 优先级最高（需 RoboMaster Client 转发键鼠），DBUS 下 custom_l/custom_r 恒 0。
- **DBUS(USART3) 与主手(USART1, 39B 0xA5+0x0302) 是两个独立串口，可同时接**：主手写 arm_ctrl 不写 rc_ctrl，不冲突；USART1 上不能同时插 VT03。

## 2026-12-16 限位刻度口径（重要，反复踩过的坑）
- JOINTx_MIN/MAX_RAD 与 CLAMP(:712-715) 用的是 relative_angle 刻度，**不是电机 pos 刻度**。无力档读限位必须看 .relative_angle，若读的是 .arm_motor_measure->pos 要先换算：J1/J2/J4 = pos - offset_rad；J3 因 JOINT3_TURN=0 = offset_rad - pos（镜像）。offset_rad 见 arm_offset_init(Arm_task.c:341/346/350/354)。
- 09:28 曾把 pos 读数直接写进限位宏，导致 J3 生效区间全负、零点 0 在区间外，CLAMP 每周期把目标夹到端点 → "一改限位 J3 就控不了/大力卡住"。09:39 按正确刻度改回（J2 [-1.467537,2.113756]、J3 [-0.106432,4.627298]），两区间含 0。
- 诊断口诀："限位一改就控不了/反方向冲" 先查区间是否含 0（主手零位读数≈0），再查刻度口径；给余量、翻 DIR、加主手平移宏都治不了这个。J3 零位天然离机械负端只有 ≈0.106 rad，余量别超过 0.04 太多。

## 2026-12-16 CUSTOM 档绝对式稳态关系与 J2 方向（数值已验证）
- 稳态：电机 pos = ctrl_angle + offset_rad，其中 ctrl_angle = 主手对应 ecd × (2π/4096) × JOINTx_DIR(Arm_task.c:263)，offset_rad 见 arm_offset_init(:341/346/350/354)。CUSTOM 跟随期 new_target_angle = joint_angle_set.jointX_angle(:680)。据此可由"臂自动停在哪"反推主手中位编码器计数：实测 pos 0.179102898 → ctrl=-0.125886917 → DIR=-1 时 joint2_ecd≈82，正向算回 0.179203390，差 0.0001 rad。
- 主手中位 ecd 不是 0 而是有小零位偏置(J2≈82 计数)，故绝对式上电必然把臂拉到一个固定姿态，属设计行为；"自动走到某位置"不是失控。
- JOINT2_DIR 正确值 = +1(与"原先不接遥控器时正常"那版一致)。符号效应只有在门禁放行(ARM_ALIGN_GAP_RAD 11.0f)、心跳稳定(500ms)、限位刻度正确、已进入跟随期(custom_track_state=2) 时才看得见；在门禁锁死/latch/过渡期慢滑期间翻 ±1 看不出任何差别，容易误判"改符号没用"。
- raw_ecd[4]={joint4_ecd,joint2_ecd,joint1_ecd,joint3_ecd}(:251-256)：**四路全对**（见上方"已澄清"条），交叉是主手槽位→臂关节的重排，不是错位。
- [2026-12-16 10:30 读控制器端代码后的补充] 真正可疑的不是顺序而是零点/命名：①`ARM_HAND4_ZERO 2350` 只对 J4(=主手 ID3 腕)再减 2350 计数≈3.605 rad，而主手端 `Usart_Send.c:21-24` 四路已各减 `Joint_n_Zero_angle`，若主手刷的是这份工程则该补偿重复，会让腕目标系统偏 -3.605 rad；需 Watch 看主手腕摆零位时 `arm_ctrl.joint_data.joint3_ecd` 是 ≈0 还是 ≈2350 来定。②`JIAzhuan_state` 实际是主手 `Key_GetMode()` 按键值(data[8..9])，`arm_reset` 是补零字节(data[10..11])恒 0，二者全工程只写不读，命名误导但无影响。③`joint_dir` 当前 {1,1,-1,1} 与参考副本老版 {1,1,1,-1} 的 J3/J4 符号正好对调，但老版配套 F1 ADC 增量式主手(带 `*4.0f`)，不可直接套用。

- [限位反不反由 TURN 决定，与 DIR 无关] JOINTx_TURN=1 → relative_angle = pos - offset(不镜像，J1/J2/J4)；TURN=0 → offset - pos(镜像，J3)。J3 限位看起来"反"只是镜像所致，且与旧限位 [0.010,4.59675] 吻合。只有改 JOINT2_TURN 才需同步镜像限位；改 JOINT2_DIR(主手读数符号)绝不能翻限位。把 J2 限位取负互换会放行超出机械端点 0.646 rad≈37°，软限位失效。
- [主手零点与行程中心] J2 生效区间 [-1.427537,2.073756] 中心 0.323110，主手中位(ecd≈82, DIR=1) ctrl=0.125786 偏负侧 0.1973 rad；两侧到端点余量差 22.6°，会造成"一侧提前到头"的表观怪象，属主手基准问题而非限位方向。
