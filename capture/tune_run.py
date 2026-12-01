# -*- coding: utf-8 -*-
"""发一条命令 + 同时录遥测 + 直接算出超调和稳定时间。

为什么需要它：
    cmd.py 只发不收，telemetry.py 只收不发，两个进程抢一个 COM 口会
    PermissionError。调参恰恰要求"发阶跃 -> 看响应"，只能在一个进程里做。

用法:
    py -3 capture/tune_run.py -p COM11 -c S=60 -t 3
    py -3 capture/tune_run.py -p COM11 -c S=60 -t 3 --log capture/logs/s2.csv
    py -3 capture/tune_run.py -p COM11 -c EX -t 0.5

输出:
    逐帧 CSV（可选）+ 终端里的 err 曲线 + 超调/稳定时间/稳态残差

注意:
    S= 模式下真车会跟着动。把车架起来（轮子离地）再跑，否则它会原地打转。
"""
import argparse
import os
import sys
import time

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)


# 固件遥测通道（task_vofa.c vofa_build_frame）
CH = ['tgtL', 'tgtR', 'actL', 'actR', 'outL', 'outR',
      'err', 'turn', 'spd', 'state', 'cdir', 'cruise',
      'isle', 'fork', 'mode', 'serr']
IDX_ERR = 6      # err x10
IDX_TURN = 7
IDX_MODE = 14
IDX_SERR = 15    # 闭环虚拟 err x10


def parse(line):
    parts = line.split(',')
    if len(parts) != len(CH):
        return None
    try:
        return [int(p) for p in parts]
    except ValueError:
        return None


def plot(series, width=64, rows=13):
    """series 是 (t, err) 列表，err 已是实际值。"""
    if not series:
        return
    errs = [e for _, e in series]
    lo, hi = min(min(errs), -1.0), max(max(errs), 1.0)
    span = hi - lo if hi - lo > 1e-9 else 1.0
    n = len(series)
    grid = [[' '] * width for _ in range(rows)]
    for c in range(width):
        i = int(c * (n - 1) / max(width - 1, 1))
        r = int((hi - errs[i]) / span * (rows - 1))
        r = max(0, min(rows - 1, r))
        grid[r][c] = '*'
    zr = int((hi - 0.0) / span * (rows - 1))
    zr = max(0, min(rows - 1, zr))
    for c in range(width):
        if grid[zr][c] == ' ':
            grid[zr][c] = '-'
    print('  err')
    for r in range(rows):
        label = ''
        if r == 0:
            label = '%7.1f' % hi
        elif r == rows - 1:
            label = '%7.1f' % lo
        elif r == zr:
            label = '%7.1f' % 0.0
        print('  %-8s|%s' % (label, ''.join(grid[r])))
    print('          +' + '-' * width)
    print('          0s%54s%.2fs' % ('', series[-1][0]))


def metrics(series, tol=2.0):
    if len(series) < 3:
        return None
    errs = [e for _, e in series]
    e0 = abs(errs[0]) if abs(errs[0]) > 1e-9 else max(abs(e) for e in errs) or 1.0
    sign0 = 1 if errs[0] >= 0 else -1

    over = 0.0
    crossed = False
    for e in errs:
        s = 1 if e >= 0 else -1
        if s != sign0:
            crossed = True
        if crossed and abs(e) > over:
            over = abs(e)

    settle = series[-1][0]
    for i in range(len(errs) - 1, -1, -1):
        if abs(errs[i]) > tol:
            settle = series[i + 1][0] if i + 1 < len(series) else series[-1][0]
            break
    else:
        settle = 0.0

    tail = errs[-max(1, len(errs) // 10):]
    return dict(peak=max(abs(e) for e in errs),
                overshoot_px=over,
                overshoot_pct=over / e0 * 100.0,
                settle=settle,
                final=sum(abs(e) for e in tail) / len(tail))


def main():
    ap = argparse.ArgumentParser(description='发命令 + 录遥测 + 算指标')
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('-c', '--cmd', required=True, help='要发的命令，如 S=60 / EX')
    ap.add_argument('-t', '--seconds', type=float, default=3.0, help='录多久')
    ap.add_argument('--log', default='', help='CSV 输出路径')
    ap.add_argument('--stop-hold', type=float, default=0.30,
                    help='err 连续稳这么久就停（秒）')
    ap.add_argument('--stop-tol', type=float, default=2.0,
                    help='稳定的判定宽度 px')
    ap.add_argument('--stop-after', type=float, default=0.60,
                    help='至少跑这么久才允许判稳定（秒）')
    ap.add_argument('--no-auto-stop', action='store_true',
                    help='关掉自动停车，跑满 -t 指定的时长')
    a = ap.parse_args()
    if a.no_auto_stop:
        a.stop_after = 1e9

    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.05)
    except Exception as e:
        print('打不开串口: %s' % e)
        print('  1) 关掉 VOFA+ / telemetry.py 再试')
        print('  2) 刚用完上一个脚本时 Windows 要缓一下，隔 1 秒再跑')
        return 1

    series = []
    rows = []
    logf = None
    try:
        ser.reset_input_buffer()

        # 先发命令，再开始计时
        ser.write((a.cmd + '\n').encode('ascii'))
        ser.flush()
        t0 = time.monotonic()

        if a.log:
            d = os.path.dirname(a.log)
            if d and not os.path.isdir(d):
                os.makedirs(d)
            logf = open(a.log, 'w', encoding='utf-8', buffering=1)
            logf.write('t,' + ','.join(CH) + '\n')

        buf = b''
        hold_since = None
        stopped = False
        while True:
            now = time.monotonic() - t0
            if now >= a.seconds:
                break
            chunk = ser.read(512)
            if chunk:
                buf += chunk
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    raw = raw.strip()
                    if not raw or b'CTRL' in raw:
                        if raw:
                            print('  固件回显: %s' % raw.decode('ascii', 'replace'))
                        continue
                    v = parse(raw.decode('ascii', 'replace'))
                    if v is None:
                        continue
                    t = time.monotonic() - t0
                    err = v[IDX_ERR] / 10.0
                    series.append((t, err))
                    rows.append(v)
                    if logf:
                        logf.write('%.4f,' % t + ','.join(str(x) for x in v) + '\n')
            # ---- 稳定检测：连续 stop_hold 秒内 |err| 都在 stop_tol 内 ----
            if now >= a.stop_after and len(series) >= 5:
                win = [e for (tt, e) in series if tt > now - a.stop_hold]
                if len(win) >= 4 and all(abs(e) <= a.stop_tol for e in win):
                    if hold_since is None:
                        hold_since = now
                    elif (now - hold_since) >= a.stop_hold:
                        stopped = True
                        break
                else:
                    hold_since = None
        if stopped:
            # 稳住就发 STOP，别让轮子一直空转
            ser.write(b'STOP' + b'\n')
            ser.flush()
            time.sleep(0.15)
    finally:
        ser.close()
        if logf:
            logf.close()

    if not series:
        print('没收到遥测。检查:')
        print('  1) 串口是不是接的 DEBUG_UART (WCH-Link SERIAL, 通常 COM11)')
        print('  2) 固件是不是最新版（T? 应该有回应）')
        return 1

    print()
    dur = series[-1][0] - series[0][0] if len(series) > 1 else 0.0
    print('  收到 %d 帧 / %.2fs  (%.0f Hz)'
          % (len(series), dur, len(series) / max(dur, 1e-6)))
    print('  模式码 v14: %d  (0=视觉 1=开环 2=闭环)' % rows[0][IDX_MODE])
    print()
    plot(series)
    print()

    m = metrics(series)
    if m:
        grade = '优秀' if (m['overshoot_pct'] <= 20 and m['settle'] <= 0.30
                          and m['final'] <= 2.0) else \
                '合格' if (m['overshoot_pct'] <= 40 and m['settle'] <= 0.60
                          and m['final'] <= 4.0) else '待调'
        print('  初始 |err|     %6.1f' % abs(series[0][1]))
        print('  峰值   |err|    %6.1f' % m['peak'])
        print('  超调          %6.1f%%  (%4.1fpx)' % (m['overshoot_pct'], m['overshoot_px']))
        print('  稳定时间       %6.3fs  (|err|<=2 之后不再超)' % m['settle'])
        print('  末段均 |err|   %6.1f' % m['final'])
        print('  评级           %s' % grade)

        if m['peak'] > 105 and abs(series[0][1]) < 100:
            print()
            print('  [!] err 撞到限幅 110 并且没回来 —— 可能是虚拟小车方向反了，')
            print('      把这次的 CSV 发给作者看。')

    if a.log:
        print()
        print('  日志: %s' % a.log)
    return 0


if __name__ == '__main__':
    sys.exit(main())
