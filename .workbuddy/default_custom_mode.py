# -*- coding: utf-8 -*-
# 2026-12-03: arm_set_behaviour.c 上电默认模式改为 ARM_CUSTOM_ANGLE（临时，绕过遥控器）
import shutil

SRC = r'D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\application\arm_set_behaviour.c'
BAK = r'D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\.workbuddy\backup_20261203\arm_set_behaviour.c.before_default_custom'

shutil.copy2(SRC, BAK)
print('backup_ok')

raw = open(SRC, 'rb').read()
text = raw.decode('gbk')          # 本工程 GBK，必须按 gbk 解

# 带 first_init 上下文的唯一匹配，且只命中 first_init 块里那一行
OLD_CTX = 'if (first_init)\r\n    {\r\n        arm_behaviour = ARM_ZERO_FORCE;'
NEW_CTX = ('if (first_init)\r\n    {\r\n        /* 2026-12-03 临时改：上电默认进自定义控制器模式，绕过遥控器限制；'
           '还原时改回 ARM_ZERO_FORCE */\r\n        arm_behaviour = ARM_CUSTOM_ANGLE;')
assert text.count(OLD_CTX) == 1, 'context match not unique: %d' % text.count(OLD_CTX)
text = text.replace(OLD_CTX, NEW_CTX, 1)

out = text.encode('gbk')          # 编不动的字符会在这里抛异常，不会写坏文件
open(SRC, 'wb').write(out)
assert len(open(SRC,'rb').read()) > 0
print('patch_ok')
