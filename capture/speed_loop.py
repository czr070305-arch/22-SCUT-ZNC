# -*- coding: utf-8 -*-
"""速度环测试：架空台阶响应 + 赛道日志复盘。

两种用法
========
A. 架空台阶（连车）

    py -3 capture/speed_loop.py -p COM11
    py -3 capture/speed_loop.py -p COM11 --levels 1200 2000 2800

    逐档改巡航速度，量实际轮速跟得多快、稳态差多少。
    车必须架空 —— 指令真实下发到电机，轮子会转。

B. 赛道日志复盘（不连车）

    py -3 capture/speed_loop.py --replay capture/logs/lap_xxx.csv

    按目标转速分档统计 |act - tgt|，看落地负载下哪个速度段跟得差。
    架空测不出负载影响，真正掉速只有落地才看得见。

为什么台阶用 S=0
================
ctrl_start 只在 IDLE/STOPPED 时清零 ctrl_ramp_ms，之后 300ms 内
base 从 CTRL_WHEEL_MIN_RPM 线性爬到 Speed（ctrl.c 的 ctrl_ramp_factor）。
每档都重启就每档都夹一段斜坡，测出来的"上升时间"全是斜坡，
看不到速度环本身。

S=0 在已经 RUN 的时候发：
  - ctrl_start 的请求被 ctrl_tick 忽略（不在 IDLE）
  - 但同一分支里的 ctrl_set_cruise(TUNE_CRUISE) 立刻生效 -> 干净阶跃
  - 虚拟 err 钉在 0 -> turn 恒 0，左右目标都等于 Speed
  - ctrl_err_valid=1 -> 不会走丢线 STOP，桌面/任何页面都能跑

所以台阶序列是：T=8,<speed> 刷新 g_tune，再 S=0 把新值搬进 ctrl_cruise。

上限
====
Speed 被 ctrl_set_cruise 钳在 CTRL_CRUISE_MIN(600) ~ CTRL_CRUISE_MAX(3000)。
超过 3000 的档位实际目标是 3000，脚本会提示钳位。

判断标准（架空）
================
  稳态偏差   < 2% 巡航     正常（空载）
             > 5%          调 Ki 或查机械
  上升时间   < 120ms       快
             120~250ms     正常
             > 250ms       偏慢，Kp 可以加
  超调       < 15%          正常
             > 25%         Kp 偏大或 Kd 不足
  out 饱和   触发即说明电压/占空比到顶，不是 PID 的问题

注意：架空时电机空载，稳态偏差天然很小。落地掉速要靠 --replay。
"""
import argparse
import csv
import os
import sys
import time

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)

# 遥测通道，和 task_vofa.c 的 vofa_build_frame 顺序一致
COLS = ['tgtL', 'tgtR', 'actL', 'actR', 'outL', 'outR',
        'err', 'turn', 'spd', 'state', 'cdir', 'cruise',
        'isle', 'fork', 'mode', 'serr']
I_TL, I_TR, I_AL, I_AR, I_OL, I_OR = 0, 1, 2, 3, 4, 5
I_CRUISE = 11

NCH = len(COLS)
T_SPEED = 8           # tune.h: TUNE_CRUISE 索引
CRUISE_MAX = 3000.0   # ctrl.h: CTRL_CRUISE_MAX
CRUISE_MIN = 600.0

DEFAULT_LEVELS = [800, 1200, 1600, 2000, 2400, 2800, 3000]


def parse(line):
    p = line.split(',')
    if len(p) != NCH:
        return None
    try:
        return [int(x) for x in p]
    except ValueError:
        return None


# ============================================================================
# 串口
# ============================================================================
class Link:
    def __init__(self, port, baud, logpath=''):
        self.ser = serial.Serial(port, baud, timeout=0.03)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.fh = None
        if logpath:
            d = os.path.dirname(logpath)
            if d and not os.path.isdir(d):
                os.makedirs(d)
            self.fh = open(logpath, 'w', encoding='utf-8', buffering=1)
            self.fh.write('tag,t,' + ','.join(COLS) + '\n')

    def drain(self):
        self.ser.reset_input_buffer()

    def send_cmd(self, cmd):
        """发命令并等回显，返回 CTRL 开头那一行。"""
        self.ser.write((cmd + '\n').encode('ascii'))
        self.ser.flush()
        t0 = time.monotonic()
        acc = b''
        while time.monotonic() - t0 < 0.25:
            c = self.ser.read(256)
            if c:
                acc += c
                if b'CTRL' in acc and b'\n' in acc.split(b'CTRL', 1)[1]:
                    break
        for ln in acc.decode('ascii', 'replace').splitlines():
            if 'CTRL' in ln:
                return ln.strip()
        return ''

    def record(self, seconds, tag=''):
        """录固定时长，返回 [(t, v16)]。"""
        self.drain()
        t0 = time.monotonic()
        buf = b''
        rows = []
        while True:
            now = time.monotonic() - t0
            if now >= seconds:
                break
            c = self.ser.read(512)
            if not c:
                continue
            buf += c
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                raw = raw.strip()
                if not raw or b'CTRL' in raw:
                    continue
                v = parse(raw.decode('ascii', 'replace'))
                if v is None:
                    continue
                t = time.monotonic() - t0
                rows.append((t, v))
                if self.fh is not None:
                    self.fh.write('%s,%.4f,%s\n'
                                  % (tag, t, ','.join(str(x) for x in v)))
        return rows

    def close(self):
        if self.fh is not None:
            try:
                self.fh.close()
            except Exception:
                pass
            self.fh = None
        try:
            self.ser.close()
        except Exception:
            pass


# ============================================================================
# 指标
# ============================================================================
def rise_time(ts, ys, y0, y1):
    """10% -> 90% 的耗时（秒）。方向由 y1-y0 的正负决定。

    返回 None 表示：幅值太小看不出（<50 RPM）、台阶方向不单调、
    或数据不够长。调用方按 '--' 显示，不要当成 0 处理 ——
    0 会被误判成"极快"。
    """
    amp = y1 - y0
    if abs(amp) < 50.0:
        return None
    lo = y0 + 0.10 * amp
    hi = y0 + 0.90 * amp
    t_lo = t_hi = None
    up = amp > 0
    for t, y in zip(ts, ys):
        if t_lo is None:
            if (up and y >= lo) or ((not up) and y <= lo):
                t_lo = t
        elif (up and y >= hi) or ((not up) and y <= hi):
            t_hi = t
            break
    if t_lo is None or t_hi is None:
        return None
    dt = t_hi - t_lo
    # 一拍之内就到位 = 采样太粗看不出来，不当成 0
    if dt < 0.005:
        return None
    return dt


def overshoot(ys, y1, up):
    if not ys:
        return 0.0
    if up:
        return max(0.0, max(ys) - y1)
    return max(0.0, y1 - min(ys))


def steady(rows, win=0.30):
    """最后 win 秒的均值。返回 (tgt_L, tgt_R, act_L, act_R) 或 None。"""
    if not rows:
        return None
    t_end = rows[-1][0]
    tail = [v for (t, v) in rows if t > t_end - win]
    if len(tail) < 3:
        tail = [v for (_, v) in rows[-5:]]
    n = float(len(tail))
    return (sum(v[I_TL] for v in tail) / n,
            sum(v[I_TR] for v in tail) / n,
            sum(v[I_AL] for v in tail) / n,
            sum(v[I_AR] for v in tail) / n)


def one_step(rows, prev_L, prev_R, label):
    """分析一档台阶，返回一行结果 dict。"""
    if len(rows) < 5:
        return None
    st = steady(rows)
    if st is None:
        return None
    tgL, tgR, acL, acR = st

    ts = [t for (t, _) in rows]
    aL = [v[I_AL] for (_, v) in rows]
    aR = [v[I_AR] for (_, v) in rows]
    oL = [v[I_OL] for (_, v) in rows]
    oR = [v[I_OR] for (_, v) in rows]

    up_L = tgL >= prev_L
    up_R = tgR >= prev_R
    r_L = rise_time(ts, aL, prev_L, tgL)
    r_R = rise_time(ts, aR, prev_R, tgR)
    os_L = overshoot(aL, tgL, up_L)
    os_R = overshoot(aR, tgR, up_R)

    return dict(
        label=label, tgL=tgL, tgR=tgR, acL=acL, acR=acR,
        errL=acL - tgL, errR=acR - tgR,
        riseL=r_L, riseR=r_R, osL=os_L, osR=os_R,
        satL=max(abs(x) for x in oL), satR=max(abs(x) for x in oR),
    )


def fmt_ms(s):
    return '%5.0fms' % (s * 1000.0) if s is not None else '   --  '


def print_table(results):
    print()
    print('  %-10s %6s %6s | %7s %7s %7s | %7s %7s %7s'
          % ('档位', 'L tgt', 'R tgt', 'L act', 'L 偏差', 'L 上升',
             'R act', 'R 偏差', 'R 上升'))
    print('  ' + '-' * 78)
    for r in results:
        print('  %-10s %6.0f %6.0f | %7.0f %7.0f %7s | %7.0f %7.0f %7s'
              % (r['label'], r['tgL'], r['tgR'], r['acL'], r['errL'],
                 fmt_ms(r['riseL']), r['acR'], r['errR'], fmt_ms(r['riseR'])))

    print()
    print('  %-10s %8s %8s %8s %8s'
          % ('档位', 'L 超调', 'R 超调', 'L out峰', 'R out峰'))
    print('  ' + '-' * 50)
    for r in results:
        print('  %-10s %8.0f %8.0f %8d %8d'
              % (r['label'], r['osL'], r['osR'], r['satL'], r['satR']))


def verdict(results):
    """给一句结论：速度环好不好、要不要调。"""
    print()
    print('  [判断]')
    bad_err = []
    slow = []
    over = []
    for r in results:
        for side, tg, e, rs, os_ in (
                ('L', r['tgL'], r['errL'], r['riseL'], r['osL']),
                ('R', r['tgR'], r['errR'], r['riseR'], r['osR'])):
            if abs(tg) < 400:
                continue
            if abs(e) / max(abs(tg), 1.0) > 0.05:
                bad_err.append('%s@%s' % (side, r['label']))
            if rs is not None and rs > 0.25:
                slow.append('%s@%s' % (side, r['label']))
            if abs(tg) > 400 and os_ / max(abs(tg), 1.0) > 0.25:
                over.append('%s@%s' % (side, r['label']))

    if not bad_err and not slow and not over:
        print('    架空状态下速度环正常：稳态偏差 <5%，上升 <250ms，超调 <25%')
        print('    落地掉速要看 --replay，空载测不到负载影响')
    else:
        if bad_err:
            print('    [!] 稳态偏差 >5%%: %s' % ', '.join(bad_err))
            print('        -> Ki 可以加，或查该侧编码器/电机')
        if slow:
            print('    [!] 上升时间 >250ms: %s' % ', '.join(slow))
            print('        -> Kp 可以加')
        if over:
            print('    [!] 超调 >25%%: %s' % ', '.join(over))
            print('        -> Kp 偏大或 Kd 不足')

    # 左右不对称
    for r in results:
        if abs(r['tgL']) > 400:
            dl = abs(r['errL']) / max(abs(r['tgL']), 1.0)
            dr = abs(r['errR']) / max(abs(r['tgR']), 1.0)
            if abs(dl - dr) > 0.03:
                print('    [!] %s 档左右偏差差 %.1f 个百分点（L %.1f%% R %.1f%%）'
                      % (r['label'], abs(dl - dr) * 100, dl * 100, dr * 100))
                print('        -> 两轮 PID 本来就分开调（左18.2/1.0/8.6 右15.0/1.0/15.0），')
                print('           差太多说明一侧硬件有问题（编码器/磁铁/换向器）')
                break


# ============================================================================
# 赛道日志复盘（不连车）
# ============================================================================
def load_csv(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        r = csv.reader(f)
        hdr = next(r)
        if 'tgtL' not in hdr:
            return None
        ix = {n: i for i, n in enumerate(hdr)}
        for p in r:
            try:
                rows.append(dict(
                    t=float(p[ix['t']]),
                    tgtL=float(p[ix['tgtL']]),
                    tgtR=float(p[ix['tgtR']]),
                    actL=float(p[ix['actL']]),
                    actR=float(p[ix['actR']]),
                    turn=float(p[ix['turn']]),
                    state=int(p[ix['state']]),
                ))
            except (ValueError, IndexError, KeyError):
                continue
    return rows


def replay(path):
    rows = load_csv(path)
    if not rows:
        print('文件不合法或没有数据: %s' % path)
        return 1

    print()
    print('  赛道日志复盘: %s' % path)
    print('  %d 帧，%.1fs' % (len(rows), rows[-1]['t'] - rows[0]['t']))
    print()
    print('  只统计在跑且走直线的帧：')
    print('    max(tgt) > 1000  排除停车/起步（停车时 tgt=0，act 也归零，')
    print('                     会把中位偏差压成 0，看起来像"跟得很好"）')
    print('    state = 0        排除元素状态机介入')
    print('    |turn| < 150     排除转弯（弯里左右轮本来就不同速）')
    print()

    # 分档：按左右轮目标中较大的那个分桶
    edges = [1000, 1600, 2000, 2400, 2600, 2800, 3000, 3200, 3600]
    print('  %-12s %6s | %7s %7s %7s | %7s %7s %7s'
          % ('max(tgt)区间', '帧数', 'L中位', 'L p90', 'L max',
             'R中位', 'R p90', 'R max'))
    print('  ' + '-' * 76)

    def bucket(lo, hi):
        return [r for r in rows
                if r['state'] == 0 and abs(r['turn']) < 150.0
                and lo <= max(abs(r['tgtL']), abs(r['tgtR'])) < hi]

    total = 0
    for lo, hi in zip(edges, edges[1:]):
        seg = bucket(lo, hi)
        if len(seg) < 10:
            continue
        total += len(seg)
        dl = sorted(abs(r['actL'] - r['tgtL']) for r in seg)
        dr = sorted(abs(r['actR'] - r['tgtR']) for r in seg)
        n = len(dl)
        mid = n // 2
        p90 = int(n * 0.9)
        print('  %-12s %6d | %7.0f %7.0f %7.0f | %7.0f %7.0f %7.0f'
              % ('%d~%d' % (lo, hi), n,
                 dl[mid], dl[p90], dl[-1],
                 dr[mid], dr[p90], dr[-1]))

    print()
    # 整体（同样排除停车帧）
    seg = [r for r in rows if r['state'] == 0 and abs(r['turn']) < 150.0
           and max(abs(r['tgtL']), abs(r['tgtR'])) > 1000]
    if seg:
        dl = sorted(abs(r['actL'] - r['tgtL']) for r in seg)
        dr = sorted(abs(r['actR'] - r['tgtR']) for r in seg)
        n = len(dl)
        print('  全体直道（%d 帧）: L 中位 %.0f p90 %.0f | R 中位 %.0f p90 %.0f'
              % (n, dl[n // 2], dl[int(n * .9)], dr[n // 2], dr[int(n * .9)]))
        print()
        # 按巡航速度看相对偏差，比绝对值更能说明"跟得上跟不上"
        for lo, hi in zip(edges, edges[1:]):
            s2 = bucket(lo, hi)
            if len(s2) < 10:
                continue
            el = sorted(abs(r['actL'] - r['tgtL']) / max(abs(r['tgtL']), 1.0)
                        for r in s2)
            m = len(el)
            print('    %5d~%-5d 相对偏差 中位 %4.1f%%  p90 %4.1f%%'
                  % (lo, hi, el[m // 2] * 100, el[int(m * .9)] * 100))
        print()
        print('  解读：')
        print('    中位偏差 = 稳态跟上没（PID 的 P/I 够不够）')
        print('    p90 偏差 = 加速/减速时跟不跟得上（响应速度）')
        print('    相对偏差 < 3%% 算好，3~8%% 勉强，> 8%% 说明这条速度跑不动')
        print('    同一速度段左右差很多 = 一侧硬件有问题')
    else:
        print('  没有可用的直道巡航帧（全部在停车或转弯）')
    return 0


# ============================================================================
# 台阶测试
# ============================================================================
def run_steps(port, baud, levels, secs, outpath, dump):
    print('=' * 66)
    print('  速度环台阶测试  ——  车必须架空！')
    print('  指令会真实下发到电机，轮子会转。车在地上会跑掉。')
    print('=' * 66)

    lk = Link(port, baud, outpath)
    print('  固件回显 T?: %s' % lk.send_cmd('T?'))
    print('  当前速度环 PID（出厂默认；Flash 里可能不同）:')
    print('    左 kp=18.2 ki=1.0 kd=8.6     右 kp=15.0 ki=1.0 kd=15.0')
    print()

    results = []
    prev_L = prev_R = 0.0

    try:
        # ---- 预热：从 IDLE 进 RUN。这一档会夹 300ms 斜坡，不参与统计 ----
        lk.send_cmd('T=%d,%d' % (T_SPEED, levels[0]))
        lk.send_cmd('S=0')
        print('  预热 %.1fs（从 IDLE 起步，含 300ms 斜坡，不统计）'
              % max(secs, 1.2))
        warm = lk.record(max(secs, 1.2), tag='warmup')
        st = steady(warm)
        if st:
            prev_L, prev_R = st[2], st[3]

        # ---- 正式台阶 ----
        # 不再发 EX：EX 会 ctrl_stop 回 STOPPED，下一个 S=0 又触发
        # 300ms 斜坡，每档都会把斜坡算进上升时间。保持 RUN 才有干净阶跃。
        for lv in levels[1:]:
            if lv > CRUISE_MAX:
                print('  [!] %d 超过 CTRL_CRUISE_MAX=%d，会被钳到 %d'
                      % (lv, CRUISE_MAX, CRUISE_MAX))
            lk.send_cmd('T=%d,%d' % (T_SPEED, lv))
            lk.send_cmd('S=0')
            rows = lk.record(secs, tag='lvl%04d' % lv)
            r = one_step(rows, prev_L, prev_R, str(lv))
            if r:
                results.append(r)
                print('  %5d  L ->%.0f 偏差%+.0f 上升%s 超调%.0f   |   '
                      'R ->%.0f 偏差%+.0f 上升%s 超调%.0f'
                      % (lv, r['acL'], r['errL'], fmt_ms(r['riseL']), r['osL'],
                         r['acR'], r['errR'], fmt_ms(r['riseR']), r['osR']))
                prev_L, prev_R = r['acL'], r['acR']
                if dump:
                    for (t, v) in rows[:20]:
                        print('       %6.3f %s' % (t, ','.join(str(x) for x in v)))

        # 测试结束，停轮
        lk.send_cmd('EX')
    finally:
        lk.close()

    if not results:
        print('没采到有效数据。检查串口和固件。')
        return 1

    print_table(results)
    verdict(results)
    print()
    print('  原始帧: %s' % outpath)
    print('  调参命令示例:')
    print('    py -3 capture/cmd.py -p %s "KPL=22.0" "KPR=18.0"' % port)
    print('    写进 Flash: py -3 capture/cmd.py -p %s SAVE --wait 3' % port)
    return 0


def main():
    ap = argparse.ArgumentParser(
        description='速度环台阶测试 / 赛道日志复盘',
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('-p', '--port', default='', help='串口，如 COM11')
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--levels', nargs='+', type=float,
                    default=DEFAULT_LEVELS,
                    help='台阶档位 RPM，默认 800 1200 1600 2000 2400 2800 3000')
    ap.add_argument('--secs', type=float, default=1.2, help='每档录多久')
    ap.add_argument('-o', '--out', default='capture/logs/speedloop_raw.csv',
                    help='原始帧 CSV')
    ap.add_argument('--dump', action='store_true', help='打印每档前 20 帧原始数据')
    ap.add_argument('--replay', default='', help='复盘已有赛道 CSV，不连车')
    a = ap.parse_args()

    if a.replay:
        return replay(a.replay)

    if not a.port:
        print('要么给 -p COM11 跑台阶，要么给 --replay xxx.csv 复盘日志')
        return 1
    if len(a.levels) < 2:
        print('--levels 至少要两个档位')
        return 1

    for i in range(3, 0, -1):
        print('  %d ... 车架空了吗' % i, end='\r', flush=True)
        time.sleep(1)
    print(' ' * 30)

    try:
        return run_steps(a.port, a.baud, a.levels, a.secs, a.out, a.dump)
    except Exception as e:
        print('出错: %s' % e)
        print('  1) VOFA+ / telemetry.py 是不是还开着（抢串口）')
        print('  2) 串口号对不对')
        return 1


if __name__ == '__main__':
    sys.exit(main())
