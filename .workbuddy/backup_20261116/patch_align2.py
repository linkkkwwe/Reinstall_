# -*- coding: utf-8 -*-
import io

p = r"application/Arm_task.c"
s = io.open(p, 'rb').read().decode('gbk')

# 1) 修掉注释里一处笔误
old = '// 遥控器模式(walking) 的目标是"累加"出来的：relative_angle_set + 摇杆增量；'
new = '// 遥控器模式的目标是"累加"出来的：relative_angle_set + 摇杆增量；'
assert s.count(old) == 1
s = s.replace(old, new, 1)

# 2) 在 get_arm_control_data 末尾补清标志（RAW 模式不经过 limit 函数）
anchor = "    joint_angle_set.joint4_angle = joint_rad[3];\n"
assert s.count(anchor) == 1
add = anchor + """
    // 不在自定义控制器模式时清掉"进档已对齐"标志。
    // 无力模式(ARM_MOTOR_RAW)走的是 DM_joint_raw_angle_control，不经过
    // DM_joint_relative_angle_limit，所以必须在每周期都会执行到的这里清，
    // 否则 自定义 -> 无力 -> 自定义 时不会重新对齐，进档仍然会跳。
    if (arm_behaviour != ARM_CUSTOM_ANGLE)
    {
        custom_align_done[0] = 0;
        custom_align_done[1] = 0;
        custom_align_done[2] = 0;
        custom_align_done[3] = 0;
    }
"""
s = s.replace(anchor, add, 1)

io.open(p, 'wb').write(s.encode('gbk'))
print("PATCH2 OK")
