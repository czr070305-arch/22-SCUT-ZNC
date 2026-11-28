# -*- coding: utf-8 -*-
"""字节安全地插入环岛调试显示到 app_menu.c（GBK 文件，新增代码全 ASCII）"""
import re, sys

PATH = 'code/app/app_menu.c'
raw = open(PATH, 'rb').read()

if b'MENU_DBG_ISLE' in raw:
    print('SKIP: already inserted')
    sys.exit(0)

BLOCK = (
    b'#define MENU_DBG_ISLE       (1)\r\n'
    b'\r\n'
    b'#if (MENU_DBG_ISLE)\r\n'
    b'/* [ISLAND DEBUG] S:state D:delta_yaw L:lap_deg, drawn at y=152 */\r\n'
    b'static uint8 menu_dbg_i32(int32 v, char *buf, uint8 n)\r\n'
    b'{\r\n'
    b'    char   tmp[12];\r\n'
    b'    uint8  k = 0;\r\n'
    b'    uint32 u;\r\n'
    b'\r\n'
    b'    if (v < 0) { buf[n ++] = \'-\'; u = (uint32)(-v); }\r\n'
    b'    else       { u = (uint32)v; }\r\n'
    b'\r\n'
    b'    if (0 == u) { tmp[k ++] = \'0\'; }\r\n'
    b'    while (0 != u) { tmp[k ++] = (char)(\'0\' + (u % 10)); u /= 10; }\r\n'
    b'    while (0 != k) { buf[n ++] = tmp[-- k]; }\r\n'
    b'    return n;\r\n'
    b'}\r\n'
    b'\r\n'
    b'static void menu_dbg_isle(void)\r\n'
    b'{\r\n'
    b'    static int s_last_st  = -1;\r\n'
    b'    static int s_last_dy  = -99999;\r\n'
    b'    static int s_last_lap = -99999;\r\n'
    b'\r\n'
    b'    int   st  = (int)island_get_state();\r\n'
    b'    int   dy  = (int)(island_get_delta_yaw() * 10.0f);\r\n'
    b'    int   lap = (int)island_get_lap_deg();\r\n'
    b'    char  buf[24];\r\n'
    b'    uint8 n = 0;\r\n'
    b'\r\n'
    b'    /* 只在数值变化时重画，静止时一秒都不刷 */\r\n'
    b'    if ((st == s_last_st) && (dy == s_last_dy) && (lap == s_last_lap))\r\n'
    b'    {\r\n'
    b'        return;\r\n'
    b'    }\r\n'
    b'    s_last_st  = st;\r\n'
    b'    s_last_dy  = dy;\r\n'
    b'    s_last_lap = lap;\r\n'
    b'\r\n'
    b'    buf[n ++] = \'S\';\r\n'
    b'    buf[n ++] = \':\';\r\n'
    b'    n = menu_dbg_i32(st, buf, n);\r\n'
    b'    buf[n ++] = \' \';\r\n'
    b'    buf[n ++] = \'D\';\r\n'
    b'    buf[n ++] = \':\';\r\n'
    b'    n = menu_dbg_i32(dy, buf, n);\r\n'
    b'    buf[n ++] = \' \';\r\n'
    b'    buf[n ++] = \'L\';\r\n'
    b'    buf[n ++] = \':\';\r\n'
    b'    n = menu_dbg_i32(lap, buf, n);\r\n'
    b'    while (n < 20) { buf[n ++] = \' \'; }\r\n'
    b'    buf[n] = 0;\r\n'
    b'\r\n'
    b'    tft180_set_font(TFT180_6X8_FONT);\r\n'
    b'    tft180_set_color(UI_PEN, UI_BG);\r\n'
    b'    tft180_show_string(0, 152, buf);\r\n'
    b'    tft180_set_font(TFT180_8X16_FONT);\r\n'
    b'}\r\n'
    b'#endif\r\n'
    b'\r\n'
)

ANCHOR = b'void app_menu_run(void)\r\n{\r\n'
if raw.count(ANCHOR) != 1:
    print('ERROR: anchor count =', raw.count(ANCHOR)); sys.exit(1)

raw = raw.replace(ANCHOR, BLOCK + ANCHOR, 1)

# 插入调用点（紧跟在按键诊断调用之后）
CALL_OLD = (
    b'#if (MENU_DBG_KEY)\r\n'
    b'    menu_dbg_key();\r\n'
    b'#endif\r\n'
)
CALL_NEW = CALL_OLD + (
    b'\r\n'
    b'#if (MENU_DBG_ISLE)\r\n'
    b'    menu_dbg_isle();\r\n'
    b'#endif\r\n'
)
if raw.count(CALL_OLD) != 1:
    print('ERROR: call anchor count =', raw.count(CALL_OLD)); sys.exit(1)
raw = raw.replace(CALL_OLD, CALL_NEW, 1)

# 加 include（纯 ASCII 行）
INC_OLD = b'#include "algorithm/ctrl.h"\r\n'
INC_NEW = INC_OLD + b'#include "algorithm/island.h"\r\n'
if raw.count(INC_OLD) != 1:
    print('ERROR: include anchor count =', raw.count(INC_OLD)); sys.exit(1)
raw = raw.replace(INC_OLD, INC_NEW, 1)

open(PATH, 'wb').write(raw)
print('OK: island debug inserted')
