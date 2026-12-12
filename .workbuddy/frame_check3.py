import math

CRC8_TAB = []
for i in range(256):
    c = i
    for _ in range(8):
        c = ((c << 1) ^ 0x31) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    CRC8_TAB.append(c)

def crc8(data, init=0xFF):
    c = init
    for b in data:
        c = CRC8_TAB[c ^ b]
    return c

def crc16_rm(data, init=0xFFFF):
    tab = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
        tab.append(c)
    c = init
    for b in data:
        c = (c >> 8) ^ tab[(c ^ b) & 0xFF]
    return c & 0xFFFF

# (seq, crc8_rx, j3_byte, crc16_lo, crc16_hi) 从用户原始粘贴逐帧抄录
frames = [
    (0xEF, 0xD5, 0xC0, 0x66, 0x0C),
    (0xF0, 0x09, 0xC0, 0x99, 0x84),
    (0xF1, 0x57, 0xC0, 0x81, 0xF0),
    (0xF2, 0xB5, 0xC0, 0xA9, 0x6C),
    (0xF3, 0xEB, 0xC0, 0xB1, 0x18),
    (0xF4, 0x68, 0xC0, 0xA7, 0x5E),
    (0xF5, 0x36, 0xC0, 0xBF, 0x2A),
    (0xF6, 0xD4, 0xC1, 0xEC, 0xB2),
    (0xF7, 0x8A, 0xC1, 0xF4, 0xC6),
    (0xF8, 0xCB, 0xC0, 0xF4, 0x38),
    (0xFA, 0x77, 0xC1, 0xBF, 0xD4),
]

out = []
ok8 = ok16 = 0
for seq, c8rx, j3b, lo, hi in frames:
    b = bytes([0xA5, 0x1E, 0x00, seq, c8rx, 0x02, 0x03, 0xFF, 0x64, 0x00, 0x00, 0xF9, j3b, 0x01, 0x89] + [0x00]*22 + [lo, hi])
    assert len(b) == 39
    c8 = crc8(b[0:4]); c16 = crc16_rm(b[0:37])
    rx16 = lo | (hi << 8)
    r8 = c8 == c8rx; r16 = c16 == rx16
    ok8 += r8; ok16 += r16
    out.append(f"seq={seq:02X} crc8 calc={c8:02X} rx={c8rx:02X} {'OK' if r8 else 'BAD'}  crc16 calc={c16:04X} rx={rx16:04X} {'OK' if r16 else 'BAD'}")

b = bytes([0xA5, 0x1E, 0x00, 0xEF, 0xD5, 0x02, 0x03, 0xFF, 0x64, 0x00, 0x00, 0xF9, 0xC0, 0x01, 0x89] + [0x00]*22 + [0x66, 0x0C])
d = b[7:37]
out.append("--- 数据段 ---")
for li, name in enumerate(["j1_ecd", "j2_ecd", "j3_ecd", "j4_ecd", "key", "reset"]):
    raw = int.from_bytes(d[li*2:li*2+2], 'big')
    s = raw - 65536 if raw > 32767 else raw
    if li < 4:
        out.append(f"{name}: raw={raw} signed={s} angle={s*math.pi*2/4096:+.4f} rad")
    else:
        out.append(f"{name}: {raw}")
out.append(f"crc8 OK {ok8}/11  crc16 OK {ok16}/11")
open(r"D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\.workbuddy\frame_check3.txt", "w", encoding="utf-8").write("\n".join(out))
print("done")
