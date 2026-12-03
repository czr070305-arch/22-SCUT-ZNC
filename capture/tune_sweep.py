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
import os
import sys
import time

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)

# 遥测通道名，和 task_vofa.c 的 vofa_build_frame 顺序一致
COLS = ['tgtL', 'tgtR', 'actL', 'actR', 'outL', 'outR',
        'err', 'turn', 'spd', 'state', 'cdir', 'cruise',
        'isle', 'fork', 'mode', 'dfb']

NCH = 16
IDX_ERR = 6
IDX_TURN = 7
IDX_MODE = 14

# tune.h 索引
T_KP_LN, T_KP_CR, T_KD, T_TMAX, T_SPEED = 0, 1, 2, 6, 8
T_FF_KAP, T_KD_YAW = 13, 14      # 2026-12-03 新增

# 阶跃幅值：直线用小值、直角用大值（图集实测直角 |err| 中位数 70.9）
STEP_SMALL = 10.0
STEP_BIG = 70.0

# 基线参数：与实车当前设置对齐（2026-12-01 提速到 3500）
# 存储值 = 实际值 / g_tune_scale，KP 类 scale=0.1
# 注意 Speed=3500 需要 ctrl.h 的 CTRL_CRUISE_MAX 已放宽到 4000，
# 否则 ctrl_set_cruise() 会静默钳到 3000，扫出来的数据全是 3000 的
TMAX_BASE = 3200
SPEED_BASE = 3200
KP_LN_BASE = 300     # 存储值 300 = 显示/实际 30.0
KP_CR_BASE = 300     # 存储值 300 = 显示/实际 30.0（2026-12-02 与固件对齐）
KD_BASE = 10         # 存储值 10  = 实际 10（2026-12-02 与固件 tune.c 对齐）
FF_KAP_BASE         = 200        # 存储值 200 = 实际 2.00
KD_YAW_BASE         = 0          # 存储值 0   = 关闭

# 外轮可达上限：用户 MOTOR TEST 实测 5000 RPM @ 60% 占空比，
# 外推满量程约 8300。电机不是瓶颈，前面按 4300 算的"外轮损失"全部作废。
# 保留这个常量只为 outer_note() 的提示，正常应始终为 0 损失。
OUTER_WHEEL_CAP = 8300.0

# RPM -> duty 实测换算（直线段 act/out 中位 1.126）
RPM_PER_DUTY = 1.126


def parse(line):
    p = line.split(',')
    if len(p) != NCH:
        return None
    try:
        return [int(x) for x in p]
    except ValueError:
        return None


class Link:
    def __init__(self, port, baud, outdir=''):
        self.ser = serial.Serial(port, baud, timeout=0.03)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.buf = b''
        self.frames = []      # (t, v[16])
        # 原始帧落盘：指标算错了可以拿 CSV 事后验算，不用重跑
        self.outdir = outdir
        self.fh = None
        if outdir:
            if not os.path.isdir(outdir):
                os.makedirs(outdir)
            self.fh = open(os.path.join(outdir, 'sweep_raw.csv'),
                           'w', encoding='utf-8', buffering=1)
            self.fh.write('tag,t,' + ','.join(COLS) + '\n')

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

    def capture(self, cmd, seconds, stop_hold=0.30, stop_tol=2.0, min_sec=0.60,
                tag=''):
        """发命令 + 采集。err 稳住就提前停，并刹车。

        stop_hold: err 连续落在这个宽度内多久算稳定（秒）
        stop_tol : 稳定的判定宽度 px
        min_sec  : 至少采这么久，避免起步就被误判成稳定
        tag      : 写进原始 CSV 的标签（哪组参数、哪种阶跃）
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
                    tstamp = time.monotonic() - t0
                    series.append((tstamp, v[IDX_ERR] / 10.0))
                    if self.fh is not None:
                        self.fh.write('%s,%.4f,%s\n'
                                      % (tag, tstamp,
                                         ','.join(str(x) for x in v)))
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
        # 稳住就刹车，别让轮子空转。
        # 必须发真正的换行符：以前写成 b'STOP' + b'\\n'（字面反斜杠），
        # 固件只能等 12ms 帧超时才认出来，白等一截还容易丢。
        self.ser.write(b'STOP\n')
        self.ser.flush()
        time.sleep(0.12)
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        return series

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


def average_metrics(ms):
    """多轮重复取平均。单轮噪音在 38ms（遥测一帧）量级，
    3 轮平均能把噪声压到 ~22ms，才看得出档位之间的真实差别。"""
    ms = [m for m in ms if m]
    if not ms:
        return None
    n = float(len(ms))
    return dict(
        e0=sum(m['e0'] for m in ms) / n,
        peak=sum(m['peak'] for m in ms) / n,
        over_px=sum(m['over_px'] for m in ms) / n,
        over_pct=sum(m['over_pct'] for m in ms) / n,
        settle=sum(m['settle'] for m in ms) / n,
        final=sum(m['final'] for m in ms) / n,
        # 附带离散度，用来看数据稳不稳
        settle_sd=_sd([m['settle'] for m in ms]),
        over_sd=_sd([m['over_pct'] for m in ms]),
        reps=len(ms),
    )


def _sd(v):
    if len(v) < 2:
        return 0.0
    m = sum(v) / len(v)
    return (sum((x - m) ** 2 for x in v) / (len(v) - 1)) ** 0.5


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


# ============================================================================
# 外轮饱和核算（固件虚拟小车不模拟，但真车会撞）
# ============================================================================
TURN_ERR_LO = 12.0
TURN_ERR_HI = 60.0


def turn_kp(err, kp_ln, kp_cr):
    a = abs(err)
    if a <= TURN_ERR_LO:
        return kp_ln
    if a >= TURN_ERR_HI:
        return kp_cr
    return kp_ln + (kp_cr - kp_ln) * (a - TURN_ERR_LO) / (TURN_ERR_HI - TURN_ERR_LO)


def outer_loss(err, kp_ln, kp_cr, speed, tmax, cap=OUTER_WHEEL_CAP):
    """算 err 这一档时，外轮撞顶让实际 turn 损失多少。

    复刻 ctrl.c：内轮保底 base=max(Speed,|turn|)，所以外轮目标 = base+|turn|
    = 2|turn|（当 |turn|>Speed）。撞 cap 后差速被砍。
    返回 (理想turn, 实际turn, 损失百分比)。
    """
    want = turn_kp(err, kp_ln, kp_cr) * err
    if want > tmax:
        want = tmax
    if want < -tmax:
        want = -tmax
    base = speed if abs(want) < speed else abs(want)
    inner = base - abs(want)
    outer = base + abs(want)
    if outer <= cap:
        return abs(want), abs(want), 0.0
    real = (cap - inner) / 2.0
    if real < 0.0:
        real = 0.0
    if abs(want) < 1e-6:
        return 0.0, 0.0, 0.0
    return abs(want), real, 100.0 * (abs(want) - real) / abs(want)


def outer_note(kp_ln, kp_cr, speed, tmax):
    """对一组参数，报 err=70/92 两档的外轮损失。"""
    parts = []
    for e in (70.0, 92.0):
        w, r, loss = outer_loss(e, kp_ln, kp_cr, speed, tmax)
        parts.append('e%02.0f:%3.0f%s' % (e, r, ('(-%.0f%%)' % loss) if loss > 1 else ''))
    return '  '.join(parts)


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
                    choices=['coarse', 'lowcr', 'hikp', 'kp', 'kd', 'fine', 'ln', 'cr',
                             'sub', 'final', 'yaw', 'ff', 'combo'],
                    help='粗网格 / 只扫 KP / 只扫 KD / 细网格')
    ap.add_argument('--secs', type=float, default=1.6, help='每次采集时长')
    ap.add_argument('--reps', type=int, default=1,
                    help='每组重复几次取平均（默认 1）。遥测 26Hz 一帧=38ms，'
                         '3 次平均才能把噪声压到看得清档位差别的程度')
    ap.add_argument('--step-small', type=float, default=STEP_SMALL,
                    help='直线阶跃幅值 px（默认 %g）。降到 4~5 才能测出 KP_LN '
                         '之间的差别，10 已经全部触底稳在 0.000s' % STEP_SMALL)
    ap.add_argument('--speed', type=float, default=SPEED_BASE,
                    help='巡航速度 RPM（默认 %g）。改了 Speed 一定要同步传这个，'
                         '否则脚本会把片上速度改回默认值' % SPEED_BASE)
    ap.add_argument('--yes', action='store_true', help='跳过 5 秒倒计时')
    ap.add_argument('--base-ln', type=int, default=None,
                    help='覆盖 KP_LN 基线（存储值），用于交叉验证')
    ap.add_argument('--base-cr', type=int, default=None,
                    help='覆盖 KP_CR 基线（存储值）')
    ap.add_argument('--base-kd', type=int, default=None,
                    help='覆盖 KD 基线')
    ap.add_argument('--base-ff', type=int, default=None,
                    help='覆盖 FF_KAP 基线（存储值，200 = 2.00）')
    ap.add_argument('--base-yaw', type=int, default=None,
                    help='覆盖 KD_YAW 基线（存储值，200 = 2.00）')
    ap.add_argument('--verbose', action='store_true', help='打印直线原始曲线前 14 帧')
    ap.add_argument('-o', '--outdir', default='capture/logs',
                    help='原始遥测 CSV 输出目录；给空串则不落盘')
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

    # 允许命令行覆盖基线，便于验证组合（每次扫完其他参数会被重置，
    # 不加这个就没法在"KP_LN=40 的语境下"去扫 KD）
    global KP_LN_BASE, KP_CR_BASE, KD_BASE, FF_KAP_BASE, KD_YAW_BASE
    if a.base_ln  is not None: KP_LN_BASE  = a.base_ln
    if a.base_cr  is not None: KP_CR_BASE  = a.base_cr
    if a.base_kd  is not None: KD_BASE     = a.base_kd
    if a.base_ff  is not None: FF_KAP_BASE = a.base_ff
    if a.base_yaw is not None: KD_YAW_BASE = a.base_yaw

    try:
        lk = Link(a.port, a.baud, a.outdir)
    except Exception as e:
        print('打不开串口: %s' % e)
        print('  关掉 VOFA+ / telemetry.py，等 1 秒再试')
        return 1
    if a.outdir:
        print('  原始遥测 -> %s' % os.path.join(a.outdir, 'sweep_raw.csv'))

    try:
        print('固件回显 T?: %s' % lk.send_cmd('T?'))

        lk.send_cmd('T=%d,%d' % (T_TMAX, TMAX_BASE))
        lk.send_cmd('T=%d,%d' % (T_SPEED, int(a.speed)))
        lk.send_cmd('T=%d,0' % T_KD)          # 先清 KD，每组组合里会再写
        print('已设 TMAX=%d  Speed=%d  KD=0' % (TMAX_BASE, int(a.speed)))

        # FF_KAP / KD_YAW 是新增维度。默认沿用基线（等于不扫），
        # 只有 yaw / ff 两个 stage 会覆盖它们。
        ff_kaps = [FF_KAP_BASE]
        kd_yaws = [KD_YAW_BASE]

        if a.stage == 'yaw':
            # 只扫 KD_YAW，其余固定当前基线
            kp_lns  = [KP_LN_BASE]
            kp_crs  = [KP_CR_BASE]
            kds     = [KD_BASE]
            kd_yaws = [0, 50, 100, 150, 200, 300, 400]
        elif a.stage == 'ff':
            # 只扫 FF_KAP
            kp_lns  = [KP_LN_BASE]
            kp_crs  = [KP_CR_BASE]
            kds     = [KD_BASE]
            ff_kaps = [0, 100, 200, 300, 400]
        elif a.stage == 'combo':
            # KP_CR × KD_YAW 二维，KD_CR 归零让陀螺仪独占阻尼
            kp_lns  = [KP_LN_BASE]
            kp_crs  = [300, 350, 400, 450]
            kds     = [0]
            kd_yaws = [0, 100, 200, 300]
        elif a.stage == 'coarse':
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
            # 只扫 KP_CR，固定 KP_LN=30.0 / KD=40。
            # Step=5（存储值），卡在 25~50 之间。
            # 电机实测 5000RPM@60%，外轮不饱和，所以这里是纯粹找
            # "响应快但不振荡"的拐点，不再受饱和干扰。
            kp_lns = [KP_LN_BASE]
            kp_crs = [250, 275, 300, 325, 350, 375, 400, 450, 500]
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

        combos = list(itertools.product(kp_lns, kp_crs, kds, ff_kaps, kd_yaws))
        reps = a.reps if a.reps > 0 else 1
        print()
        print('共 %d 组 × %d 次重复，预计 %d 秒'
              % (len(combos), reps,
                 int(len(combos) * reps * (a.secs * 2 + 1.2))))
        print()

        results = []
        hdr = ('  %-3s %5s %5s %3s %4s %4s | %-26s | %-26s | %7s | %s' % (
            '#', 'KP_LN', 'KP_CR', 'KD', 'FF', 'YAW', '直线 S=10', '直角 S=70',
            '总分', '外轮'))
        print(hdr)
        print('  ' + '-' * (len(hdr) - 2))

        for i, (kl, kc, kd, kf, ky) in enumerate(combos, 1):
            lk.send_cmd('T=%d,%d' % (T_KP_LN, kl))
            lk.send_cmd('T=%d,%d' % (T_KP_CR, kc))
            lk.send_cmd('T=%d,%d' % (T_KD, kd))
            lk.send_cmd('T=%d,%d' % (T_FF_KAP, kf))
            lk.send_cmd('T=%d,%d' % (T_KD_YAW, ky))

            mss, mcs = [], []
            raw_s = []
            for rep in range(reps):
                tag = 'n%02d_r%d_kl%d_kc%d_kd%d_kf%d_ky%d' % (i, rep, kl, kc, kd, kf, ky)
                rs = lk.capture('S=%g' % a.step_small, a.secs,
                                tag=tag + '_sm')
                if rep == 0:
                    raw_s = rs
                mss.append(metrics(rs, e0=a.step_small))
                mcs.append(metrics(lk.capture('S=%g' % STEP_BIG, a.secs,
                                              tag=tag + '_big'),
                                   e0=STEP_BIG))

            ms = average_metrics(mss)
            mc = average_metrics(mcs)
            sc = 0.5 * score(ms, False) + 0.5 * score(mc, True)
            note = outer_note(kl / 10.0, kc / 10.0, a.speed, TMAX_BASE)
            results.append(dict(kl=kl, kc=kc, kd=kd, kf=kf, ky=ky,
                                ms=ms, mc=mc, sc=sc, note=note))

            extra = ''
            if reps > 1 and mc:
                # 重复之间的离散度：比标准差还小就说明差别是噪声
                extra = '  ±%.3fs/±%.1f%%' % (mc['settle_sd'], mc['over_sd'])
            print('  %-3d %5g %5g %3g %4g %4g | %-26s | %-26s | %7.1f | %s%s'
                  % (i, kl / 10.0, kc / 10.0, kd, kf / 100.0, ky / 100.0,
                     show(ms), show(mc), sc, note, extra))
            if a.verbose and raw_s:
                print('       直线原始: ' + ' '.join('%.1f' % e for _, e in raw_s[:14]))

        print()
        print('  [外轮] 列 = Speed=%d 下 err=70/92 时实际拿到的 turn，'
              '括号是外轮撞 %.0f RPM 被砍掉的比例'
              % (int(a.speed), OUTER_WHEEL_CAP))
        print('  固件虚拟小车不模拟这个封顶，所以"直角 S=70"列的数字偏乐观；')
        print('  挑参数时以外轮损失小的为准，仿真指标只用来排除振荡。')

        print()
        print('=' * 66)
        print('  排名（前 6）')
        print('=' * 66)
        print('  %-4s %6s %6s %4s %6s %6s %8s %8s %8s' %
              ('#', 'KP_LN', 'KP_CR', 'KD', 'FF', 'YAW',
               '直/稳定', '弯/稳定', '总分'))
        print('  ' + '-' * 60)
        for r in sorted(results, key=lambda x: -x['sc'])[:6]:
            print('  %-4d %6.1f %6.1f %4g %6.2f %6.2f %8.3f %8.3f %8.1f'
                  % (1 + results.index(r), r['kl'] / 10.0, r['kc'] / 10.0,
                     r['kd'], r['kf'] / 100.0, r['ky'] / 100.0,
                     r['ms']['settle'] if r['ms'] else -1,
                     r['mc']['settle'] if r['mc'] else -1,
                     r['sc']))

        best = max(results, key=lambda x: x['sc'])
        print()
        print('  最优: KP_LN=%.1f  KP_CR=%.1f  KD=%g  FF_KAP=%.2f  KD_YAW=%.2f'
              % (best['kl'] / 10.0, best['kc'] / 10.0, best['kd'],
                 best['kf'] / 100.0, best['ky'] / 100.0))
        print('  直线: %s' % show(best['ms']))
        print('  直角: %s' % show(best['mc']))
        print()
        print('  写入命令:')
        print('    py -3 capture/cmd.py -p %s "T=0,%d" "T=1,%d" "T=2,%d" '
              '"T=13,%d" "T=14,%d"'
              % (a.port, best['kl'], best['kc'], best['kd'],
                 best['kf'], best['ky']))

        # 把最优参数留在片上
        lk.send_cmd('T=%d,%d' % (T_KP_LN, best['kl']))
        lk.send_cmd('T=%d,%d' % (T_KP_CR, best['kc']))
        lk.send_cmd('T=%d,%d' % (T_KD, best['kd']))
        lk.send_cmd('T=%d,%d' % (T_FF_KAP, best['kf']))
        lk.send_cmd('T=%d,%d' % (T_KD_YAW, best['ky']))
        lk.send_cmd('EX')
        print('  已把最优参数写入片上，并退出注入模式。')

    finally:
        lk.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
