# -*- coding: utf-8 -*-
"""自动网格搜索转向参数。

流程：对每组 (KP_LN, KP_CR, KD_CR)
  1. 用 T= 命令写参数
  2. 跑 S=10   （直线小偏差）  采集指标
  3. 跑 S=70   （直角大偏差）  采集指标
  4. 综合评分

数据来自固件里的虚拟小车，不依赖真实赛道图像。
车必须架空——指令会真实下发到电机，轮子会转。

用法:
    py -3 capture/tune_sweep.py -p COM11
    py -3 capture/tune_sweep.py -p COM11 --fast
    py -3 capture/tune_sweep.py -p COM11 --stage kd
"""
import argparse
import itertools
import sys
import time

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)

NCH = 16
IDX_ERR = 6
IDX_TURN = 7
IDX_MODE = 14

# tune.h 索引
T_KP_LN, T_KP_CR, T_KD, T_TMAX, T_SPEED = 0, 1, 2, 6, 8

# 阶跃幅值：直线用小值、直角用大值（图集实测直角 |err| 中位数 70.9）
STEP_SMALL = 10.0
STEP_BIG = 70.0

# 基线参数：与 code/algorithm/tune.c 出厂表对齐（2026-12-01 Speed 改 2800）
# 存储值 = 实际值 / g_tune_scale，KP 类 scale=0.1
TMAX_BASE = 3200
SPEED_BASE = 2800
KP_LN_BASE = 300     # 存储值 300 = 显示/实际 30.0
KP_CR_BASE = 250     # 存储值 250 = 显示/实际 25.0
KD_BASE = 40         # 存储值 40  = 实际 40


def parse(line):
    p = line.split(',')
    if len(p) != NCH:
        return None
    try:
        return [int(x) for x in p]
    except ValueError:
        return None


class Link:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.03)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.buf = b''
        self.frames = []      # (t, v[16])

    def drain(self):
        """把缓冲区里的遥测全部读掉，丢弃。"""
        chunk = self.ser.read(4096)
        if chunk:
            self.buf += chunk
        self.buf = b''
        self.ser.reset_input_buffer()

    def send(self, cmd):
        self.ser.write((cmd + '\n').encode('ascii'))
        self.ser.flush()
        time.sleep(0.06)

    def send_cmd(self, cmd):
        """发命令并等回显。"""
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

    def capture(self, cmd, seconds, stop_hold=0.30, stop_tol=2.0, min_sec=0.60):
        """发命令 + 采集。err 稳住就提前停，并刹车。

        stop_hold: err 连续落在这个宽度内多久算稳定（秒）
        stop_tol : 稳定的判定宽度 px
        min_sec  : 至少采这么久，避免起步就被误判成稳定
        """
        self.drain()
        self.ser.write((cmd + '\n').encode('ascii'))
        self.ser.flush()
        t0 = time.monotonic()
        buf = b''
        series = []
        hold_since = None
        while True:
            now = time.monotonic() - t0
            if now >= seconds:
                break
            c = self.ser.read(512)
            if c:
                buf += c
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    raw = raw.strip()
                    if not raw or b'CTRL' in raw:
                        continue
                    v = parse(raw.decode('ascii', 'replace'))
                    if v is None:
                        continue
                    series.append((time.monotonic() - t0, v[IDX_ERR] / 10.0))
            # ---- 稳定检测：窗口内全部在 ±stop_tol ----
            if now >= min_sec and len(series) >= 5:
                win = [e for (tt, e) in series if tt > now - stop_hold]
                if len(win) >= 4 and all(abs(e) <= stop_tol for e in win):
                    if hold_since is None:
                        hold_since = now
                    elif (now - hold_since) >= stop_hold:
                        break
                else:
                    hold_since = None
        # 稳住就刹车，别让轮子空转
        self.ser.write(b'STOP' + b'\\n')
        self.ser.flush()
        time.sleep(0.12)
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        return series

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def metrics(series, tol=2.0, e0=None):
    if len(series) < 5:
        return None
    # 丢掉最前面 2 帧：可能还是上一组的状态
    s = series[2:]
    if len(s) < 3:
        s = series
    errs = [e for _, e in s]
    # e0 由调用方传阶跃幅值。不能用第一帧实测值：
    # 阶跃发生时 err 已经在衰减，分母偏小会让超调百分比虚高
    # （实测同一组参数：用实测值算 63%，用幅值算 22%）。
    if e0 is None:
        e0 = abs(errs[0])
    e0 = abs(e0)
    if e0 < 1e-6:
        e0 = max(abs(e) for e in errs) or 1.0
    sign0 = 1 if errs[0] >= 0 else -1

    over = 0.0
    crossed = False
    for e in errs:
        sg = 1 if e >= 0 else -1
        if sg != sign0:
            crossed = True
        if crossed and abs(e) > over:
            over = abs(e)

    settle = s[-1][0]
    for i in range(len(errs) - 1, -1, -1):
        if abs(errs[i]) > tol:
            settle = s[i + 1][0] if i + 1 < len(s) else s[-1][0]
            break
    else:
        settle = 0.0

    tail = errs[-max(2, len(errs) // 8):]
    return dict(
        e0=e0,
        peak=max(abs(e) for e in errs),
        over_px=over,
        over_pct=over / e0 * 100.0,
        settle=settle,
        final=sum(abs(e) for e in tail) / len(tail),
    )


def score(m, is_corner):
    if m is None:
        return -1e9
    s = 0.0
    s -= 15.0 * m['final']             # 末段残差：收敛质量
    s -= 60.0 * m['settle']            # 稳定时间
    s -= 0.35 * m['over_pct']          # 超调
    if is_corner and m['peak'] > 100 and abs(m['final']) > 20:
        s -= 500.0                     # 冲限幅没回来 = 根本没转过去
    return s


def show(m):
    if m is None:
        return '  (无数据)'
    return ('超调%5.1f%% 稳定%6.3fs 末段%5.1f' %
            (m['over_pct'], m['settle'], m['final']))


def main():
    ap = argparse.ArgumentParser(description='自动网格搜索转向参数')
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--stage', default='coarse',
                    choices=['coarse', 'lowcr', 'hikp', 'kp', 'kd', 'fine', 'ln', 'cr', 'sub', 'final'],
                    help='粗网格 / 只扫 KP / 只扫 KD / 细网格')
    ap.add_argument('--secs', type=float, default=1.6, help='每次采集时长')
    ap.add_argument('--yes', action='store_true', help='跳过 5 秒倒计时')
    ap.add_argument('--verbose', action='store_true', help='打印直线原始曲线前 14 帧')
    a = ap.parse_args()

    print('=' * 66)
    print('  自动调参  ——  车必须架空！')
    print('  指令会真实下发到电机，轮子会转。车在地上会跑掉。')
    print('=' * 66)
    if not a.yes:
        for i in range(5, 0, -1):
            print('  %d ...' % i, end='\r', flush=True)
            time.sleep(1)
        print(' ' * 12)

    try:
        lk = Link(a.port, a.baud)
    except Exception as e:
        print('打不开串口: %s' % e)
        print('  关掉 VOFA+ / telemetry.py，等 1 秒再试')
        return 1

    try:
        print('固件回显 T?: %s' % lk.send_cmd('T?'))

        lk.send_cmd('T=%d,%d' % (T_TMAX, TMAX_BASE))
        lk.send_cmd('T=%d,%d' % (T_SPEED, SPEED_BASE))
        lk.send_cmd('T=%d,0' % T_KD)          # 先清 KD，每组组合里会再写
        print('已设 TMAX=%d  Speed=%d  KD=0' % (TMAX_BASE, SPEED_BASE))

        if a.stage == 'coarse':
            kp_lns = [10, 25, 50, 100]
            kp_crs = [100, 200, 350, 500]
            kds = [0]
        elif a.stage == 'lowcr':
            kp_lns = [50, 100, 150]
            kp_crs = [20, 30, 50, 70, 100]
            kds = [0]
        elif a.stage == 'ln':
            # 只扫 KP_LN，固定当前 KP_CR=25.0 / KD=40
            kp_lns = [200, 250, 300, 350, 400, 500, 700]
            kp_crs = [KP_CR_BASE]
            kds = [KD_BASE]
        elif a.stage == 'final':
            # 三组候选：KP_LN 保守/激进 × 是否加 KD
            kp_lns = [250, 300, 350]
            kp_crs = [KP_CR_BASE]
            kds = [20, 30, 40]
        elif a.stage == 'sub':
            # 只扫 KP_LN（小步长），其余固定当前基线
            kp_lns = [250, 300, 350, 400]
            kp_crs = [KP_CR_BASE]
            kds = [KD_BASE]
        elif a.stage == 'cr':
            # 只扫 KP_CR，固定当前 KP_LN=30.0 / KD=40
            kp_lns = [KP_LN_BASE]
            kp_crs = [150, 200, 250, 300, 350, 450]
            kds = [KD_BASE]
        elif a.stage == 'hikp':
            kp_lns = [150, 200, 250, 300]
            kp_crs = [30, 50, 70]
            kds = [0]
        elif a.stage == 'kp':
            kp_lns = [10, 25, 50, 100]
            kp_crs = [100, 200, 350, 500]
            kds = [0]
        elif a.stage == 'kd':
            # 只扫 KD_CR，KP 固定当前基线（Speed=2800 下 dfb 更大，
            # KD 等效阻尼比 2200 时强 27%，40 可能偏钝）
            kp_lns = [KP_LN_BASE]
            kp_crs = [KP_CR_BASE]
            kds = [0, 10, 20, 30, 40, 60]
        else:
            kp_lns = [25, 50]
            kp_crs = [200, 350, 500]
            kds = [0, 20, 40]

        combos = list(itertools.product(kp_lns, kp_crs, kds))
        print()
        print('共 %d 组，预计 %d 秒'
              % (len(combos), int(len(combos) * (a.secs * 2 + 1.2))))
        print()

        results = []
        hdr = '  %-3s %7s %7s %5s | %-30s | %-30s | %8s' % (
            '#', 'KP_LN', 'KP_CR', 'KD', '直线 S=10', '直角 S=70', '总分')
        print(hdr)
        print('  ' + '-' * (len(hdr) - 2))

        for i, (kl, kc, kd) in enumerate(combos, 1):
            lk.send_cmd('T=%d,%d' % (T_KP_LN, kl))
            lk.send_cmd('T=%d,%d' % (T_KP_CR, kc))
            lk.send_cmd('T=%d,%d' % (T_KD, kd))

            raw_s = lk.capture('S=%g' % STEP_SMALL, a.secs)
            ms = metrics(raw_s, e0=STEP_SMALL)
            mc = metrics(lk.capture('S=%g' % STEP_BIG, a.secs), e0=STEP_BIG)

            sc = 0.5 * score(ms, False) + 0.5 * score(mc, True)
            results.append(dict(kl=kl, kc=kc, kd=kd,
                                ms=ms, mc=mc, sc=sc))

            print('  %-3d %7g %7g %5g | %-30s | %-30s | %8.1f'
                  % (i, kl / 10.0, kc / 10.0, kd, show(ms), show(mc), sc))
            if a.verbose:
                print('       直线原始: ' + ' '.join('%.1f' % e for _,e in raw_s[:14]))

        print()
        print('=' * 66)
        print('  排名（前 6）')
        print('=' * 66)
        print('  %-4s %8s %8s %6s %9s %9s %9s' %
              ('#', 'KP_LN', 'KP_CR', 'KD', '直/稳定', '弯/稳定', '总分'))
        print('  ' + '-' * 60)
        for r in sorted(results, key=lambda x: -x['sc'])[:6]:
            print('  %-4d %8.1f %8.1f %6g %9.3f %9.3f %9.1f'
                  % (1 + results.index(r), r['kl'] / 10.0, r['kc'] / 10.0,
                     r['kd'],
                     r['ms']['settle'] if r['ms'] else -1,
                     r['mc']['settle'] if r['mc'] else -1,
                     r['sc']))

        best = max(results, key=lambda x: x['sc'])
        print()
        print('  最优: KP_LN=%.1f  KP_CR=%.1f  KD=%g'
              % (best['kl'] / 10.0, best['kc'] / 10.0, best['kd']))
        print('  直线: %s' % show(best['ms']))
        print('  直角: %s' % show(best['mc']))
        print()
        print('  写入命令:')
        print('    py -3 capture/cmd.py -p %s "T=0,%d" "T=1,%d" "T=2,%d"'
              % (a.port, best['kl'], best['kc'], best['kd']))

        # 把最优参数留在片上
        lk.send_cmd('T=%d,%d' % (T_KP_LN, best['kl']))
        lk.send_cmd('T=%d,%d' % (T_KP_CR, best['kc']))
        lk.send_cmd('T=%d,%d' % (T_KD, best['kd']))
        lk.send_cmd('EX')
        print('  已把最优参数写入片上，并退出注入模式。')

    finally:
        lk.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
