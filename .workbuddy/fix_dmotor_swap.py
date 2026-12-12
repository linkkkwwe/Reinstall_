# -*- coding: utf-8 -*-
# 2026-11-24 二次更正：J2/J3=DM-J4340，J1/J4/夹爪=DM-J4310
import shutil, sys

path = r"D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\application\DMMotor.c"
backup = r"D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\.workbuddy\backup_20261124\DMMotor.c.before_j2j3_swap"

raw = open(path, 'rb').read().decode('gbk')
shutil.copy2(path, backup)

txt = raw

def rep(s, old, new, expect):
    n = s.count(old)
    assert n == expect, "FAIL [%d!=%d] %r" % (n, expect, old)
    return s.replace(old, new)

# ---- 1. 头部注释整体更正 ----
old_hdr = (
"// -------------------------- 核心：电机参数表（2026-11-24 按实际装机改写） --------------------------\n"
"// 实际装机：J1(0x01)=DM-J4340、J4(0x04)=DM-J4340（±4π 多圈关节，减速比40，峰值27Nm）\n"
"//           J2(0x02)=DM-J4310、J3(0x03)=DM-J4310、夹爪(0x05)=DM-J4310\n"
)
new_hdr = (
"// -------------------------- 核心：电机参数表（2026-11-24 二次更正：J2/J3=4340） --------------------------\r\n"
"// 实际装机（更正后）：J2(0x02)=DM-J4340、J3(0x03)=DM-J4340（减速比40，峰值27Nm，扛大臂/小臂自重）\r\n"
"//                     J1(0x01)=DM-J4310、J4(0x04)=DM-J4310、夹爪(0x05)=DM-J4310\r\n"
)
txt = rep(txt, old_hdr, new_hdr, 1)

old_tail = (
"// [!] 4340 若要跑满 ±4π(约12.57rad)，默认 PMAX=12.5 差 0.07rad 表示不了——\n"
"//     需把 J1/J4 两颗电机的 PMAX 寄存器与下面 P_MAX 同时改成 13.0f。\n"
)
new_tail = (
"// [!] 注意：J1/J4 现为 4310，P_MAX=12.5 表示不了 ±4π(≈12.566rad) 的满行程——\r\n"
"//     J1/J4 行程若真要超出 ±12.5rad，需把对应电机 PMAX 寄存器与本表 P_MAX 同时调大；\r\n"
"//     行程在 ±12.5rad 内则不用动。\r\n"
)
txt = rep(txt, old_tail, new_tail, 1)

# ---- 2. 槽位行注释 ----
txt = rep(txt, "// DM-J4340（关节1 腰，多圈）", "// DM-J4310（关节1 腰）", 1)
txt = rep(txt, "// DM-J4310（关节2 肩）", "// DM-J4340（关节2 肩，减速比40，峰值27Nm）", 1)
txt = rep(txt, "// DM-J4310（关节3 肘）", "// DM-J4340（关节3 肘）", 1)
txt = rep(txt, "// DM-J4340（关节4 腕，多圈）", "// DM-J4310（关节4 腕）", 1)

# ---- 3. 分槽位替换 V/T 量程（逐行扫描，只在对应槽内改） ----
lines = txt.split('\n')
cur = None
n_v30, n_v45, n_t10, n_t27 = 0, 0, 0, 0
for i, ln in enumerate(lines):
    if '[DM4310_ID]' in ln: cur = 'J1'
    elif '[DM10010_ID]' in ln: cur = 'J2'
    elif '[DM8009_ID]' in ln: cur = 'J3'
    elif '[DM6220_ID]' in ln: cur = 'J4'
    elif '[DMJIAZHUAN_ID]' in ln: cur = 'G'
    if cur == 'J1' or cur == 'J4':
        if 'V_MIN' in ln and '-45.0f' in ln: lines[i] = ln.replace('-45.0f', '-30.0f'); n_v30 += 1
        elif 'V_MAX' in ln and '45.0f' in ln: lines[i] = ln.replace('45.0f', '30.0f'); n_v30 += 1
        elif 'T_MIN' in ln and '-27.0f' in ln: lines[i] = ln.replace('-27.0f', '-10.0f'); n_t10 += 1
        elif 'T_MAX' in ln and '27.0f' in ln: lines[i] = ln.replace('27.0f', '10.0f'); n_t10 += 1
    elif cur == 'J2' or cur == 'J3':
        if 'V_MIN' in ln and '-30.0f' in ln: lines[i] = ln.replace('-30.0f', '-45.0f'); n_v45 += 1
        elif 'V_MAX' in ln and '30.0f' in ln: lines[i] = ln.replace('30.0f', '45.0f'); n_v45 += 1
        elif 'T_MIN' in ln and '-10.0f' in ln: lines[i] = ln.replace('-10.0f', '-27.0f'); n_t27 += 1
        elif 'T_MAX' in ln and '10.0f' in ln: lines[i] = ln.replace('10.0f', '27.0f'); n_t27 += 1

assert (n_v30, n_t10, n_v45, n_t27) == (4, 4, 4, 4), \
    "FAIL counts v30=%d t10=%d v45=%d t27=%d" % (n_v30, n_t10, n_v45, n_t27)

out = '\n'.join(lines)
data = out.encode('gbk')          # 先编码，编码失败就直接抛异常，不落盘
open(path, 'wb').write(data)
print("OK  v30=%d t10=%d v45=%d t27=%d  bytes=%d" % (n_v30, n_t10, n_v45, n_t27, len(data)))
