import os
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
p = os.path.join(root, 'MDK-ARM', 'can.uvprojx')
b = open(p, 'rb').read()
sep = b'\\'
# 找 feed_4310.c 的 File 节点，精确按字节插一个新节点
needle = b'              <FileName>feed_4310.c</FileName>'
i = b.find(needle)
print('needle at', i)
print(repr(b[i-20:i+220]))
assert i >= 0
start = b.rfind(b'            <File>\n', 0, i)
end = b.find(b'            </File>\n', i) + len(b'            </File>\n')
assert start >= 0 and end > start
block = b[start:end]
print('block =', repr(block))
newblock = (b'            <File>\n'
            b'              <FileName>feed_speed_debug.c</FileName>\n'
            b'              <FileType>1</FileType>\n'
            b'              <FilePath>..' + sep + b'application' + sep + b'feed_speed_debug.c</FilePath>\n'
            b'            </File>\n')
assert b'feed_speed_debug.c' not in b
out = b[:end] + newblock + b[end:]
open(p, 'wb').write(out)
print('patched size', len(out), 'CRLF', out.count(b'\r\n'), 'LF', out.count(b'\n'))
