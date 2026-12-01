# -*- coding: utf-8 -*-
"""给车发一条串口命令，打印返回。

为什么单独写一个：
    telemetry.py 是只读的（收遥测），不能发。调参要一边看曲线一边改，
    两个进程抢一个 COM 口会 PermissionError，所以发命令用这个，
    看完就退出，不常驻。

用法:
    py -3 capture/cmd.py -p COM11 T?
    py -3 capture/cmd.py -p COM11 T=0,140
    py -3 capture/cmd.py -p COM11 E=60
    py -3 capture/cmd.py -p COM11 "T=0,140" "T=1,350"   # 一次发多条

注意:
    车上的固件必须支持这些命令。发出去的字符串末尾会自动加 \\n。
    T? 的回显是一整行 CTRL T 开头的文本，其余命令回 CTRL OK / CTRL ERR。
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--wait', type=float, default=0.25,
                    help='每条命令后等多久收回应（秒）')
    ap.add_argument('cmds', nargs='+', help='要发的命令，可给多条')
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except Exception as e:
        print('打不开串口: %s' % e)
        print('检查: 1) 有没有别的程序占着（telemetry.py / VOFA 是否还开着）')
        print('      2) 端口号对不对（WCH-Link 通常是 COM11）')
        return 1

    try:
        for c in args.cmds:
            payload = (c + '\n').encode('ascii')
            ser.write(payload)
            ser.flush()

            t0 = time.monotonic()
            reply = b''
            while (time.monotonic() - t0) < args.wait:
                chunk = ser.read(256)
                if chunk:
                    reply += chunk
                    # 收到以 CTRL 开头的完整一行就算数
                    if b'\n' in reply and b'CTRL' in reply:
                        break

            # 遥测每秒 100 帧，回显夹在中间。只挑 CTRL 开头的行。
            lines = [ln for ln in reply.decode('ascii', 'replace').splitlines()
                     if 'CTRL' in ln]
            if lines:
                for ln in lines:
                    print('%s  ->  %s' % (c, ln.strip()))
            else:
                print('%s  ->  (无回应)' % c)
    finally:
        ser.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
