# -*- coding: ascii -*-
"""Remove the island debug display block from app_menu.c (GBK file)."""
import sys

PATH = 'code/app/app_menu.c'
raw = open(PATH, 'rb').read()

if b'MENU_DBG_ISLE' not in raw:
    print('SKIP: not present')
    sys.exit(0)

# 1) 删除 include
INC = b'#include "algorithm/island.h"\r\n'
if raw.count(INC) != 1:
    print('ERROR: include count =', raw.count(INC))
    sys.exit(1)
raw = raw.replace(INC, b'', 1)

# 2) 删除调用块
CALL = (
    b'\r\n'
    b'#if (MENU_DBG_ISLE)\r\n'
    b'    menu_dbg_isle();\r\n'
    b'#endif\r\n'
)
if raw.count(CALL) != 1:
    print('ERROR: call count =', raw.count(CALL))
    sys.exit(1)
raw = raw.replace(CALL, b'', 1)

# 3) 删除函数块：#define MENU_DBG_ISLE 起，到对应 #endif\r\n 结束
START = b'#define MENU_DBG_ISLE       (1)\r\n'
s = raw.find(START)
if s < 0:
    print('ERROR: start not found')
    sys.exit(1)

ENDF = b'}\r\n#endif\r\n\r\n'
e = raw.find(ENDF, s)
if e < 0:
    print('ERROR: end not found')
    sys.exit(1)
raw = raw[:s] + raw[e + len(ENDF):]

open(PATH, 'wb').write(raw)
print('OK: island debug removed')
