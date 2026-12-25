import os
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
app = os.path.join(root, 'application')

def load(p):
    return open(p, 'rb').read().decode('gbk')

def save(p, s):
    open(p, 'wb').write(s.encode('gbk'))

def rep(s, o, n, tag):
    assert s.count(o) == 1, (tag, s.count(o))
    return s.replace(o, n)

# ---------- header ----------
p = os.path.join(app, 'feed_speed_debug.h')
s = load(p)
o = 'extern volatile uint8_t  feed_dbg_use_rpm;      /* 1=用 rpm_set(默认), 0=用 feed_dbg_speed(rad/s) */\r\n'
n = o + 'extern volatile uint8_t  feed_dbg_raw;          /* 1=最简只管转(跳过全部门禁), 0=完整保护(默认) */\r\n'
s = rep(s, o, n, 'h1')
o = '    uint8_t  state;       /* 0=OFF 1=等待使能应答 2=RUN 3=停机中 */'
n = '    uint8_t  state;       /* 0=OFF 1=等待使能应答 2=RUN 3=停机中 4=裸奔 */'
s = rep(s, o, n, 'h2')
save(p, s)
print('header patched')

# ---------- source ----------
p = os.path.join(app, 'feed_speed_debug.c')
s = load(p)

o = '#define DBG_STOP     3U\r\n'
n = o + '#define DBG_RAW      4U\r\n'
s = rep(s, o, n, 'c1')

o = 'volatile uint8_t  feed_dbg_use_rpm    = 1U;\r\n'
n = o + 'volatile uint8_t  feed_dbg_raw        = 0U;\r\n'
s = rep(s, o, n, 'c2')

o = 'static uint8_t  state = DBG_OFF;\r\n'
n = o + 'static uint32_t raw_enable_ms = 0U;\r\nstatic uint8_t  raw_on = 0U;\r\n'
s = rep(s, o, n, 'c3')

# raw 模式不夹 speed_limit，只夹 V_MAX（避免 12 位回绕）
o = '    target = clampf(clampf(target, -p->V_MAX, p->V_MAX), -limit, limit);\r\n'
n = ('    target = clampf(target, -p->V_MAX, p->V_MAX);\r\n'
     '    if (!feed_dbg_raw) target = clampf(target, -limit, limit);\r\n')
s = rep(s, o, n, 'c4')

# 诊断回填之后插入裸奔分支
o = ('    feed_dbg.remaining_ms = (state == DBG_RUN && feed_dbg_run_ms &&\r\n'
     '                             now - started_ms < feed_dbg_run_ms)\r\n'
     '                            ? (feed_dbg_run_ms - (now - started_ms)) : 0U;\r\n')
raw_code = ('\r\n'
            '    /* ---- 最简"只管转"模式：跳过全部门禁/超时/飞车/温度/互斥 ----\r\n'
            '       用独立开关 feed_dbg_raw，不看 feed_dbg_en（wheel_bench_tick 每拍会清它）。\r\n'
            '       只保留 V_MAX/KD/T 量程限幅，因为 float_to_uint 无限幅会让 12 位回绕。 */\r\n'
            '    if (feed_dbg_raw) {\r\n'
            '        /* 让 feed_tick 停在 IDLE 只发只读查询，不再抢发失能帧；\r\n'
            '           feed_dbg.state 非零同时挡住 wheel_bench 与点动启动。 */\r\n'
            '        feed_diag.state = FEED_IDLE;\r\n'
            '        if (!raw_on) {\r\n'
            '            raw_on = 1U;\r\n'
            '            state = DBG_OFF;\r\n'
            '            feed_dbg.frames = 0U;\r\n'
            '            raw_enable_ms = last_tx_ms = now;\r\n'
            '            dbg_mode(0xFC);                 /* 使能一次，不等应答 */\r\n'
            '        } else if (now - raw_enable_ms >= 100U) {\r\n'
            '            raw_enable_ms = now;\r\n'
            '            dbg_mode(0xFC);                 /* 兜底补使能 */\r\n'
            '        }\r\n'
            '        feed_dbg.state = DBG_RAW;\r\n'
            '        feed_dbg.reason = 0U;\r\n'
            '        if (now - last_tx_ms >= period) {\r\n'
            '            last_tx_ms = now;\r\n'
            '            if (dbg_speed_frame(target, kd, ff)) ++feed_dbg.frames;\r\n'
            '        }\r\n'
            '        return;\r\n'
            '    }\r\n'
            '    if (raw_on) {\r\n'
            '        raw_on = 0U;\r\n'
            '        state = DBG_OFF;\r\n'
            '        dbg_mode(0xFD);\r\n'
            '    }\r\n')
s = rep(s, o, o + raw_code, 'c5')
save(p, s)
print('source patched')

for q in ['feed_speed_debug.c', 'feed_speed_debug.h']:
    b = open(os.path.join(app, q), 'rb').read()
    print(q, 'size', len(b), 'CRLF', b.count(b'\r\n'), 'LF', b.count(b'\n'))
