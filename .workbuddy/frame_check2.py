import math

# CRC8 table: poly 0x31, init 0xFF (standard RM)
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

# CRC16 table exactly as in DMA_CAN CRC.c (reflected 0x8005, init 0xFFFF)
def crc16_rm(data, init=0xFFFF):
    # build the exact wCRC_Table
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

frames_hex = [
"A5 1E 00 EF D5 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 66 0C",
"A5 1E 00 F0 09 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 99 84",
"A5 1E 00 F1 57 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 81 F0",
"A5 1E 00 F2 B5 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 A9 6C",
"A5 1E 00 F3 EB 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 B1 18",
"A5 1E 00 F4 68 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 A7 5E",
"A5 1E 00 F5 36 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 BF 2A",
"A5 1E 00 F6 D4 02 03 FF 64 00 00 F9 C1 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 EC B2",
"A5 1E 00 F7 8A 02 03 FF 64 00 00 F9 C1 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 F4 C6",
"A5 1E 00 F8 CB 02 03 FF 64 00 00 F9 C0 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 F4 38",
"A5 1E 00 FA 77 02 03 FF 64 00 00 F9 C1 01 89 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 BF D4",
]

out = []
ok8 = ok16 = 0
for hx in frames_hex:
    b = bytes(int(x, 16) for x in hx.split())
    c8_calc = crc8(b[0:4]); c8_rx = b[4]
    c16_calc = crc16_rm(b[0:37])
    le = b[37] | (b[38] << 8)      # Append 写法：低字节在前
    be = (b[37] << 8) | b[38]
    r8 = c8_calc == c8_rx
    r16 = (c16_calc == le) or (c16_calc == be)
    ok8 += r8; ok16 += r16
    out.append(f"seq={b[3]:02X}  crc8 calc={c8_calc:02X} rx={c8_rx:02X} {'OK' if r8 else 'BAD'}  crc16 calc={c16_calc:04X} rx_le={le:04X} {'OK' if r16 else 'BAD'}")

# 数据解读
b = bytes(int(x, 16) for x in frames_hex[0].split())
d = b[7:37]
out.append("--- 数据段解读 (data[0..29] @ bytes 7..36) ---")
labels = ["j1_ecd", "j2_ecd", "j3_ecd", "j4_ecd", "key", "reset"]
for li in range(6):
    raw = int.from_bytes(d[li*2:li*2+2], 'big')
    s = raw - 65536 if raw > 32767 else raw
    if li < 4:
        out.append(f"{labels[li]}: raw={raw} signed={s} angle={s*math.pi*2/4096:+.4f} rad")
    else:
        out.append(f"{labels[li]}: {raw}")
out.append(f"crc8 OK {ok8}/11   crc16 OK {ok16}/11")
open(r"D:\robomaster资料\25.接入裁判系统可行 - 副本\25.接入裁判系统可行\18.修改标定参数\7.遥控器控制机械臂\.workbuddy\frame_check2.txt","w",encoding="utf-8").write("\n".join(out))
print("done")
