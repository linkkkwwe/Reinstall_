# -*- coding: utf-8 -*-
import io

p = r"application/Arm_task.c"
s = io.open(p, 'rb').read().decode('gbk')

# A) 首次进档对齐：同时把"上一次目标"也拉到当前实际位置，
#    否则限速基准是上一个模式留下的旧目标，机械臂会先往旧目标跑。
old_a = """            custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
            custom_align_ref[idx]    = ctrl_angle;
            custom_align_done[idx]   = 1;
"""
new_a = """            custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
            custom_align_ref[idx]    = ctrl_angle;
            custom_align_done[idx]   = 1;
            // 限速基准也拉到现在：上一个模式（尤其是无力模式被手掰过）留下的
            // relative_angle_set 可能离实际位置很远，不清掉会先往旧目标冲。
            arm_motor->relative_angle_set = arm_motor->relative_angle;
"""
assert s.count(old_a) == 1
s = s.replace(old_a, new_a, 1)

# B) 控制器后插上时的二次对齐，同样把限速基准拉正
old_b = """                custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
                custom_align_ref[idx]    = ctrl_angle;
                custom_align_synced[idx] = 1;
"""
new_b = """                custom_align_offset[idx] = arm_motor->relative_angle - ctrl_angle;
                custom_align_ref[idx]    = ctrl_angle;
                custom_align_synced[idx] = 1;
                arm_motor->relative_angle_set = arm_motor->relative_angle;
"""
assert s.count(old_b) == 1
s = s.replace(old_b, new_b, 1)

io.open(p, 'wb').write(s.encode('gbk'))
print("PATCH3 OK")
