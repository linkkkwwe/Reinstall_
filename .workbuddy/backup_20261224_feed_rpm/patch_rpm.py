import os
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
app = os.path.join(root, 'application')

def load(p):
    return open(p, 'rb').read().decode('gbk')

def save(p, s):
    open(p, 'wb').write(s.encode('gbk'))

# ---------- header ----------
p = os.path.join(app, 'feed_speed_debug.h')
s = load(p)
o = 'extern volatile float    feed_dbg_speed;        /* 目标转速 rad/s, 正负换向 */\r\n'
n = o + ('extern volatile float    feed_dbg_rpm_set;      /* 目标转速 r/min, 正负换向(默认入口) */\r\n'
         'extern volatile uint8_t  feed_dbg_use_rpm;      /* 1=用 rpm_set(默认), 0=用 feed_dbg_speed(rad/s) */\r\n')
assert s.count(o) == 1, ('h1', s.count(o))
s = s.replace(o, n)

o = '    uint32_t remaining_ms;/* 本次运行剩余时间 */\r\n'
n = o + ('    float    cmd_rpm;     /* 实际下发的目标转速 r/min */\r\n'
         '    float    err_rpm;     /* 目标 - 实测, r/min */\r\n')
assert s.count(o) == 1, ('h2', s.count(o))
s = s.replace(o, n)
save(p, s)
print('header patched')

# ---------- source ----------
p = os.path.join(app, 'feed_speed_debug.c')
s = load(p)
o = 'volatile float    feed_dbg_speed       = 0.0f;\r\n'
n = o + ('volatile float    feed_dbg_rpm_set    = 0.0f;\r\n'
         'volatile uint8_t  feed_dbg_use_rpm    = 1U;\r\n')
assert s.count(o) == 1, ('c1', s.count(o))
s = s.replace(o, n)

o = '    target = clampf(clampf(feed_dbg_speed, -p->V_MAX, p->V_MAX), -limit, limit);\r\n'
n = ('    if (feed_dbg_use_rpm) {\r\n'
     '        target = feed_dbg_rpm_set / RPM_PER_RADPS;   /* r/min -> rad/s */\r\n'
     '    } else {\r\n'
     '        target = feed_dbg_speed;                      /* 备用 rad/s 入口 */\r\n'
     '    }\r\n'
     '    target = clampf(clampf(target, -p->V_MAX, p->V_MAX), -limit, limit);\r\n')
assert s.count(o) == 1, ('c2', s.count(o))
s = s.replace(o, n)

o = '    feed_dbg.rpm = m->vel * RPM_PER_RADPS;\r\n'
n = o + ('    feed_dbg.cmd_rpm = target * RPM_PER_RADPS;\r\n'
         '    feed_dbg.err_rpm = feed_dbg.cmd_rpm - feed_dbg.rpm;\r\n')
assert s.count(o) == 1, ('c3', s.count(o))
s = s.replace(o, n)
save(p, s)
print('source patched')

for q in ['feed_speed_debug.c', 'feed_speed_debug.h']:
    b = open(os.path.join(app, q), 'rb').read()
    print(q, 'size', len(b), 'CRLF', b.count(b'\r\n'), 'LF', b.count(b'\n'))
