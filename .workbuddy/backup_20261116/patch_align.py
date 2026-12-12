# -*- coding: utf-8 -*-
import io, sys

p = r"application/Arm_task.c"
s = io.open(p, 'rb').read().decode('gbk')

# ---------------- 1) 文件作用域的软对齐状态 ----------------
anchor1 = "Joint_angle joint_angle_set;\t\t\n"
if anchor1 not in s:
    # 退化匹配：只按变量名找行
    idx = s.index("Joint_angle joint_angle_set;")
    end = s.index("\n", idx) + 1
    anchor1 = s[idx:end]

statics = anchor1 + """
// ---------------------- 自定义控制器进档软对齐 ----------------------
// 遥控器模式(walking) 的目标是"累加"出来的：relative_angle_set + 摇杆增量；
// 自定义控制器给的是"绝对"读数：joint_angle_set。
// 两者单位一样但基准不同，若进档后直接把控制器读数当目标，机械臂会从
// 当前姿态瞬间飞到旋钮对应的姿态（最大约 1.6 rad，即 90 度），非常危险。
// 这里在进档第一帧记一个偏置：偏置 = 当前实际角度 - 控制器当前读数，
// 之后 目标 = 控制器读数 + 偏置，等于"接着当前姿态继续走"，不会跳变。
static fp32    custom_align_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static fp32    custom_align_ref[4]    = {0.0f, 0.0f, 0.0f, 0.0f};
static uint8_t custom_align_done[4]   = {0, 0, 0, 0};   // 本档是否已对齐
static uint8_t custom_align_synced[4] = {0, 0, 0, 0};   // 是否已确认控制器在发真实数据
// 自定义模式下目标角每周期(2ms)最多变化多少 rad，0.02 rad/2ms 约等于 10 rad/s。
// 作用：任何原因造成的大跳变（控制器上电瞬间、按 Z 重置读数等）都变成一段
//       快速斜坡而不是一记冲击。嫌跟不上手就把它调大，想更柔和就调小。
#define CUSTOM_TARGET_SLEW_STEP  0.02f

"""

assert s.count(anchor1) == 1
s = s.replace(anchor1, statics, 1)

# ---------------- 2) 改写 DM_joint_relative_angle_limit 的自定义分支 ----------------
mark_a = "    if (arm_behaviour == ARM_CUSTOM_ANGLE)\n    {"
mark_b = "        new_target_angle = arm_motor->relative_angle_set + joint_angle;\n    }\n"

a = s.index(mark_a)
b = s.index(mark_b, a) + len(mark_b)

new_block = """    // 关节索引：J1=0, J2=1, J3=2, J4=3
    uint8_t idx = 0;
    if      (arm_motor == &arm_control.arm_j2_motor) idx = 1;
    else if (arm_motor == &arm_control.arm_j3_motor) idx = 2;
    else if (arm_motor == &arm_control.arm_j4_motor) idx = 3;

    if (arm_behaviour == ARM_CUSTOM_ANGLE)
    {
        // 取本关节对应的控制器读数
        fp32 ctrl_angle = joint_angle_set.joint1_angle;
        if      (idx == 1) ctrl_angle = joint_angle_set.joint2_angle;
        else if (idx == 2) ctrl_angle = joint_angle_set.joint3_angle;
        else if (idx == 3) ctrl_angle = joint_angle_set.joint4_angle;

        if (!custom_align_done[idx])
        {
            // 进档第一帧：目标对齐到当前实际姿态，保证这一拍目标 = 当前角度
            custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
            custom_align_ref[idx]    = ctrl_angle;
            custom_align_done[idx]   = 1;
            // 读数明显非 0 => 控制器已经在发数据，后面不用再对齐
            custom_align_synced[idx] = (ctrl_angle > 0.0001f || ctrl_angle < -0.0001f) ? 1 : 0;
        }
        else if (!custom_align_synced[idx])
        {
            // 进档时控制器还没上电/没发帧，读数恒为 0；
            // 等它真的发出第一帧有变化的数据时再对齐一次，避免突然飞向旋钮位置
            fp32 d = ctrl_angle - custom_align_ref[idx];
            if (d > 0.0001f || d < -0.0001f)
            {
                custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
                custom_align_ref[idx]    = ctrl_angle;
                custom_align_synced[idx] = 1;
            }
        }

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
    }
"""

s = s[:a] + new_block + s[b:]

io.open(p, 'wb').write(s.encode('gbk'))
print("PATCH OK")
