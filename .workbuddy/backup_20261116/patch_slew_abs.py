# -*- coding: utf-8 -*-
# 把"偏置对齐"方案改成"限速滑向控制器绝对读数"方案：
# 进档后各关节从当前实际位置平滑滑到旋钮对应位置，之后绝对映射。
import io

p = 'application/Arm_task.c'
s = io.open(p, 'rb').read().decode('gbk')

# ---------- 1) 替换头部的注释 + 变量定义 ----------
old_head = """// 自定义控制器给的是"绝对"读数：joint_angle_set。
// 两者单位一样但基准不同，若进档后直接把控制器读数当目标，机械臂会从
// 当前姿态瞬间飞到旋钮对应的姿态（最大约 1.6 rad，即 90 度），非常危险。
// 这里在进档第一帧记一个偏置：偏置 = 当前实际角度 - 控制器当前读数，
// 之后 目标 = 控制器读数 + 偏置，等于"接着当前姿态继续走"，不会跳变。
static fp32    custom_align_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 当前实际角 - 控制器读数
static fp32    custom_align_last[4]   = {0.0f, 0.0f, 0.0f, 0.0f};  // 上一拍的控制器读数
static uint8_t custom_align_done[4]   = {0, 0, 0, 0};               // 本档是否已对齐
// 控制器读数在一个控制周期(2ms)内跳变超过这个值，就判断为"基准变了"：
// 控制器刚上电、按 Z 重新置零、换档等等。人手转旋钮 2ms 里转不出 0.2 rad
// （约 11 度），所以正常操作不会被误判成跳变。
#define CUSTOM_CTRL_JUMP_THRESHOLD  0.2f
// 自定义模式下目标角每周期(2ms)最多变化多少 rad，0.02 rad/2ms 约等于 10 rad/s。
// 作用：任何原因造成的大跳变（控制器上电瞬间、按 Z 重置读数等）都变成一段
//       快速斜坡而不是一记冲击。嫌跟不上手就把它调大，想更柔和就调小。
#define CUSTOM_TARGET_SLEW_STEP  0.02f"""

new_head = """// 自定义控制器给的是"绝对"读数：joint_angle_set，与 relative_angle 同基准。
// 直接把读数当目标的话，进档瞬间差值最大约 1.6 rad，机械臂会"飞"过去。
// 做法：目标每周期(2ms)只允许向读数靠近 CUSTOM_TARGET_SLEW_STEP——
// 进档后各关节从当前实际位置平滑滑到旋钮对应的位置（差值大的关节滑得久，
// 差值小的先到，各走各的斜坡），到位后就是真正的绝对映射：旋钮指哪、臂到哪。
static uint8_t custom_track_init[4] = {0, 0, 0, 0};  // 进档第一帧是否已把斜坡基准拉到实际位置
// 自定义模式下目标角每周期(2ms)最多变化多少 rad：0.01 ≈ 5 rad/s，
// 1.6 rad 的进档差值约 0.32 s 走完。嫌进档滑得太慢就调大，想更缓就调小。
#define CUSTOM_TARGET_SLEW_STEP  0.01f"""

assert old_head in s, 'head not found'
s = s.replace(old_head, new_head, 1)

# ---------- 2) 替换 CUSTOM 分支主体 ----------
old_body = """        if (!custom_align_done[idx])
        {
            // 进档第一帧：把目标对齐到当前实际姿态，这一拍目标就等于当前角度
            custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
            custom_align_done[idx]   = 1;
            // 限速基准也拉到现在：上一个模式（尤其是无力模式被手掰过）留下的
            // relative_angle_set 可能离实际位置很远，不清掉会先往旧目标冲。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
        }
        else
        {
            // 读数突然大幅跳变（控制器后插上、按 Z 重置读数、上位机改参数等），
            // 说明读数的"基准"变了，不是人手在转旋钮：重新对齐一次，不追这个跳变。
            fp32 ctrl_step = ctrl_angle - custom_align_last[idx];
            if (ctrl_step > CUSTOM_CTRL_JUMP_THRESHOLD || ctrl_step < -CUSTOM_CTRL_JUMP_THRESHOLD)
            {
                custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
                arm_motor->relative_angle_set = arm_motor->relative_angle;
            }
        }
        custom_align_last[idx] = ctrl_angle;

        new_target_angle = ctrl_angle + custom_align_offset[idx];

        // 限速：目标角每周期最多变化 CUSTOM_TARGET_SLEW_STEP
        if (new_target_angle > arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP)
            new_target_angle = arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP;
        else if (new_target_angle < arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP)
            new_target_angle = arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP;
    }
    else
    {
        // 其他模式（遥控器/初始）：目标角度 = 上一次目标角度 + 增量
        new_target_angle = arm_motor->relative_angle_set + joint_angle;
        custom_align_done[idx] = 0;     // 离开自定义模式，下次进档重新对齐
    }"""

new_body = """        if (!custom_track_init[idx])
        {
            // 进档第一帧：把斜坡起点拉到当前实际位置（上一个模式可能被手掰过，
            // 留下的 relative_angle_set 不可信），然后从这儿开始滑向旋钮读数。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
            custom_track_init[idx] = 1;
        }

        // 目标就是旋钮的绝对读数，靠每周期限速逼近
        new_target_angle = ctrl_angle;

        // 限速：目标角每周期最多变化 CUSTOM_TARGET_SLEW_STEP
        if (new_target_angle > arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP)
            new_target_angle = arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP;
        else if (new_target_angle < arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP)
            new_target_angle = arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP;
    }
    else
    {
        // 其他模式（遥控器/初始）：目标角度 = 上一次目标角度 + 增量
        new_target_angle = arm_motor->relative_angle_set + joint_angle;
        custom_track_init[idx] = 0;     // 离开自定义模式，下次进档重新取基准
    }"""

assert old_body in s, 'body not found'
s = s.replace(old_body, new_body, 1)

# ---------- 3) 替换 get_arm_control_data 里的清标志块 ----------
old_clear = """    // 不在自定义控制器模式时清掉"进档已对齐"标志。
    // 无力模式(ARM_MOTOR_RAW)走的是 DM_joint_raw_angle_control，不经过
    // DM_joint_relative_angle_limit，所以必须在每周期都会执行到的这里清，
    // 否则 自定义 -> 无力 -> 自定义 时不会重新对齐，进档仍然会跳。
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        custom_align_done[0] = 0;
        custom_align_done[1] = 0;
        custom_align_done[2] = 0;
        custom_align_done[3] = 0;
    }"""

new_clear = """    // 不在自定义控制器模式时清掉"进档已取基准"标志。
    // 无力模式(ARM_MOTOR_RAW)走的是 DM_joint_raw_angle_control，不经过
    // DM_joint_relative_angle_limit，所以必须在每周期都会执行到的这里清，
    // 否则 自定义 -> 无力(手掰过) -> 自定义 时斜坡起点不对，进档会先滑错方向。
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        custom_track_init[0] = 0;
        custom_track_init[1] = 0;
        custom_track_init[2] = 0;
        custom_track_init[3] = 0;
    }"""

assert old_clear in s, 'clear block not found'
s = s.replace(old_clear, new_clear, 1)

io.open(p, 'wb').write(s.encode('gbk'))

# 校验
print('brace balance:', s.count('{') - s.count('}'))
print('paren balance:', s.count('(') - s.count(')'))
for name in ['custom_align_offset', 'custom_align_last', 'custom_align_done', 'CUSTOM_CTRL_JUMP_THRESHOLD']:
    print('残留', name, ':', s.count(name))
print('custom_track_init:', s.count('custom_track_init'))
print('CUSTOM_TARGET_SLEW_STEP:', s.count('CUSTOM_TARGET_SLEW_STEP'))
