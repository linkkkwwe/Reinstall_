# -*- coding: utf-8 -*-
import io

p = r"application/Arm_task.c"
s = io.open(p, 'rb').read().decode('gbk')

# ---------- 1) 状态变量：把 synced 改成"上一拍读数"，用跳变检测统一处理 ----------
old_static = """static fp32    custom_align_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static fp32    custom_align_ref[4]    = {0.0f, 0.0f, 0.0f, 0.0f};
static uint8_t custom_align_done[4]   = {0, 0, 0, 0};   // 本档是否已对齐
static uint8_t custom_align_synced[4] = {0, 0, 0, 0};   // 是否已确认控制器在发真实数据
"""
new_static = """static fp32    custom_align_offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // 当前实际角 - 控制器读数
static fp32    custom_align_last[4]   = {0.0f, 0.0f, 0.0f, 0.0f};  // 上一拍的控制器读数
static uint8_t custom_align_done[4]   = {0, 0, 0, 0};               // 本档是否已对齐
// 控制器读数在一个控制周期(2ms)内跳变超过这个值，就判断为"基准变了"：
// 控制器刚上电、按 Z 重新置零、换档等等。人手转旋钮 2ms 里转不出 0.2 rad
// （约 11 度），所以正常操作不会被误判成跳变。
#define CUSTOM_CTRL_JUMP_THRESHOLD  0.2f
"""
assert s.count(old_static) == 1
s = s.replace(old_static, new_static, 1)

# ---------- 2) 对齐逻辑：跳变检测替代原来的 synced 启发式 ----------
old_block = """        if (!custom_align_done[idx])
        {
            // 进档第一帧：目标对齐到当前实际姿态，保证这一拍目标 = 当前角度
            custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
            custom_align_ref[idx]    = ctrl_angle;
            custom_align_done[idx]   = 1;
            // 限速基准也拉到现在：上一个模式（尤其是无力模式被手掰过）留下的
            // relative_angle_set 可能离实际位置很远，不清掉会先往旧目标冲。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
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
                arm_motor->relative_angle_set = arm_motor->relative_angle;
            }
        }
"""
new_block = """        if (!custom_align_done[idx])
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
"""
assert s.count(old_block) == 1
s = s.replace(old_block, new_block, 1)

io.open(p, 'wb').write(s.encode('gbk'))
print("PATCH4 OK")
