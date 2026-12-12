# -*- coding: utf-8 -*-
# 双速率方案：过渡期慢速滑向目标，到位后切高速跟随（基本跟手，仍防毛刺）
import io

p = 'application/Arm_task.c'
s = io.open(p, 'rb').read().decode('gbk')

# ---------- 1) 头部：变量与宏 ----------
old_head = """static uint8_t custom_track_init[4] = {0, 0, 0, 0};  // 进档第一帧是否已把斜坡基准拉到实际位置
// 自定义模式下目标角每周期(2ms)最多变化多少 rad：0.01 ≈ 5 rad/s，
// 1.6 rad 的进档差值约 0.32 s 走完。嫌进档滑得太慢就调大，想更缓就调小。
#define CUSTOM_TARGET_SLEW_STEP  0.01f"""

new_head = """// 每个关节的跟随状态：0=未进档(需取基准) 1=过渡期(慢速滑向旋钮位置) 2=跟随期(直接跟)
static uint8_t custom_track_state[4] = {0, 0, 0, 0};
// 过渡期速率：0.01 rad/2ms ≈ 5 rad/s，1.6 rad 的进档差值约 0.32 s 滑完。
// 嫌进档滑得太慢就调大，想更缓就调小。
#define CUSTOM_TARGET_SLEW_STEP  0.01f
// 跟随期速率：0.05 rad/2ms = 25 rad/s，人手拧旋钮永远碰不到这个上限，
// 所以跟随期等效于"直接跟"；但仍保留限速，万一串口毛刺让读数瞬移，
// 目标最多以 25 rad/s 追，不会瞬间冲出去。
#define CUSTOM_TARGET_SLEW_FAST  0.05f
// 距目标小于这个值(约 3 度)就认为过渡完成，切入跟随期。
#define CUSTOM_ALIGN_BAND        0.05f"""

assert old_head in s, 'head not found'
s = s.replace(old_head, new_head, 1)

# ---------- 2) CUSTOM 分支主体 ----------
old_body = """        if (!custom_track_init[idx])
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

new_body = """        if (custom_track_state[idx] == 0)
        {
            // 进档第一帧：把斜坡起点拉到当前实际位置（上一个模式可能被手掰过，
            // 留下的 relative_angle_set 不可信），然后进入过渡期，慢速滑向旋钮位置。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
            custom_track_state[idx] = 1;
        }

        // 目标就是旋钮的绝对读数，靠每周期限速逼近
        new_target_angle = ctrl_angle;

        if (custom_track_state[idx] == 1)
        {
            // 过渡期：慢速滑，靠近到 CUSTOM_ALIGN_BAND 以内就切跟随期
            if (new_target_angle > arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP)
                new_target_angle = arm_motor->relative_angle_set + CUSTOM_TARGET_SLEW_STEP;
            else if (new_target_angle < arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP)
                new_target_angle = arm_motor->relative_angle_set - CUSTOM_TARGET_SLEW_STEP;

            if (new_target_angle > ctrl_angle - CUSTOM_ALIGN_BAND &&
                new_target_angle < ctrl_angle + CUSTOM_ALIGN_BAND)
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
    }"""

assert old_body in s, 'body not found'
s = s.replace(old_body, new_body, 1)

# ---------- 3) 清标志块 ----------
old_clear = """    // 不在自定义控制器模式时清掉"进档已取基准"标志。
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

new_clear = """    // 不在自定义控制器模式时把跟随状态复位。
    // 无力模式(ARM_MOTOR_RAW)走的是 DM_joint_raw_angle_control，不经过
    // DM_joint_relative_angle_limit，所以必须在每周期都会执行到的这里清，
    // 否则 自定义 -> 无力(手掰过) -> 自定义 时斜坡起点不对，进档会先滑错方向。
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        custom_track_state[0] = 0;
        custom_track_state[1] = 0;
        custom_track_state[2] = 0;
        custom_track_state[3] = 0;
    }"""

assert old_clear in s, 'clear block not found'
s = s.replace(old_clear, new_clear, 1)

io.open(p, 'wb').write(s.encode('gbk'))

print('brace balance:', s.count('{') - s.count('}'))
print('paren balance:', s.count('(') - s.count(')'))
print('残留 custom_track_init:', s.count('custom_track_init'))
print('custom_track_state:', s.count('custom_track_state'))
print('SLEW_FAST:', s.count('CUSTOM_TARGET_SLEW_FAST'))
print('ALIGN_BAND:', s.count('CUSTOM_ALIGN_BAND'))
