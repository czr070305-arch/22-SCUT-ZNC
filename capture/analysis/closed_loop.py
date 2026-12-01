# -*- coding: utf-8 -*-
"""离线闭环仿真：把 ctrl_tick() 的控制律 + 标定过的车体模型接成闭环，
扫转向参数。

为什么需要它（而不是直接用固件里的 S= 虚拟小车）：
    固件 sim_step() 里 SIM_HEAD_K=1.5，err=70 时一拍 vth 涨 15.2°，
    derr 必然撞 CTRL_KD_DERR_MAX=25 的钳位，KD 项变成常数 ——
    KD 扫出来 0/10/20/30/40 全部等价，测不出高低。

    真车日志（lap_20261201_171748.csv）实测弯中 |derr| 中位只有
    1.0 px/拍，p90 才 5.1，离钳位很远。两者差 5~26 倍，
    说明固件的虚拟车是个"过阻尼病态"模型，不能用来选 KD。

这个脚本：
    - 控制律：逐行复刻 ctrl.c 的 ctrl_tick()（含内轮保底、KD 门控）
    - 车体：二阶横向模型，用真车日志标定出来的时间常数
    - 闭环：err 反馈 -> turn -> 差速 -> 车辆位移 -> 新 err

能回答：
    - 这组 KD 在真车动态下会不会在下降沿反向打过头
    - 稳定时间/超调随 KD 的趋势（相对排序可信）

不能回答：
    - 绝对时间（车体模型是线性的，真车有摩擦/打滑/轮胎滑移）
    - 视觉延迟和噪声（模型假设 err 无延迟无噪声）

用法:
    py -3 capture/analysis/closed_loop.py
    py -3 capture/analysis/closed_loop.py --sweep kd 0 10 20 30 40 50 60
    py -3 capture/analysis/closed_loop.py --sweep kp-cr 15 20 25 30 35
    py -3 capture/analysis/closed_loop.py --fit capture/logs/lap_20261201_171748.csv
"""

import argparse
import csv
import math
import os
import sys

# ============================================================================
# 控制律常量：与 ctrl.h 一致
# ============================================================================
TURN_ERR_LO = 12.0
TURN_ERR_HI = 60.0
KD_GATE_LO = 5.0
KD_GATE_HI = 12.0
KD_DERR_MAX = 25.0
TURN_DEAD_ZONE = 1.5
INNER_WHEEL_MIN = 0.0
WHEEL_MIN = 520.0
ERR_CLAMP = 110.0

CTRL_DT = 0.004        # ctrl_tick 周期 4ms
SIM_DT = 0.020         # 固件 sim_step 每 5 拍调一次 20ms

# 基线参数（tune.c 出厂默认，2026-12-01）
BASE = dict(
    kp_ln=30.0,
    kp_cr=25.0,
    kd_cr=40.0,
    tmax=3200.0,
    speed=2800.0,
)

# RPM -> cm/s 换算，和固件 sim_step 一致
RPM_TO_CMS = 0.0909

# 真车日志标定的乘法增益：d_err/dt = -G * (left-right) * err
# 来源 capture/logs/lap_20261201_171748.csv，21 个有效样本
# 中位 0.00234（p25 0.00081, p75 0.00409）
G_DEFAULT = 0.00234


# ============================================================================
# 控制律（复刻 ctrl.c）
# ============================================================================
def kp_of(err, kp_ln, kp_cr):
    a = abs(err)
    if a <= TURN_ERR_LO:
        return kp_ln
    if a >= TURN_ERR_HI:
        return kp_cr
    return kp_ln + (kp_cr - kp_ln) * (a - TURN_ERR_LO) / (TURN_ERR_HI - TURN_ERR_LO)


def kd_weight(a_err, d_err):
    g = a_err if a_err > d_err else d_err
    if g >= KD_GATE_HI:
        return 1.0
    if g > KD_GATE_LO:
        return (g - KD_GATE_LO) / (KD_GATE_HI - KD_GATE_LO)
    return 0.0


def control_step(err, derr, p):
    """一拍完整控制律，返回 (left, right, turn)。逐行对应 ctrl.c。"""
    # PID 内部 e = -err，过死区
    e = -err
    if abs(e) < TURN_DEAD_ZONE:
        e = 0.0

    kp = kp_of(err, p['kp_ln'], p['kp_cr'])
    turn = kp * e

    # out_max = TMAX
    om = p['tmax']
    if turn > om:
        turn = om
    if turn < -om:
        turn = -om

    # Kd 阻尼
    if p['kd_cr'] > 0.0:
        w = kd_weight(abs(err), abs(derr))
        if w > 0.0:
            turn -= p['kd_cr'] * w * derr

    # 内轮保底：base = max(Speed, |turn|)
    base = p['speed']
    if abs(turn) > base:
        base = abs(turn)
    if base < WHEEL_MIN:
        base = WHEEL_MIN

    # turn_lim = min(base - inner, TMAX)
    turn_lim = base - INNER_WHEEL_MIN
    if turn_lim < 0.0:
        turn_lim = 0.0
    if turn_lim > p['tmax']:
        turn_lim = p['tmax']
    if turn > turn_lim:
        turn = turn_lim
    if turn < -turn_lim:
        turn = -turn_lim

    left = base - turn
    right = base + turn
    if left < 0.0:
        left = 0.0
    if right < 0.0:
        right = 0.0
    return left, right, turn


# ============================================================================
# 车体模型
# ============================================================================
class Plant:
    """乘法误差模型（从真车日志标定）。

    物理形式：
        d_err/dt = -G * (left - right) * err

    为什么是这个形式：
        对真车日志按 err 分档统计 -d_err/dt / (left-right)，
        发现它不是常数，而是随 |err| 线性增长（err 0~20 时 0.028,
        20~40 时 0.148, 40~60 时 0.148 px/s/RPM）。除以 err 后
        才是常数 —— 说明差异项对误差的作用是乘性的：
        差异越大转得越快，误差越大也转得越快。

    等价的一阶时间常数：
        tau = 1 / (G * |left - right|)
        差异 2800 RPM 时 tau≈0.15s，1400 RPM 时 tau≈0.30s。
        这解释了真车直角平均持续 0.48s（70px 衰减到 2px 要 3.6 个 tau）。

    对比固件 sim_step：
        它用 SIM_HEAD_K=1.5 让 vth 一拍涨 15°，等效 tau≈0.04s，
        比真车快 3.6 倍，derr 必然撞 25px 钳位 —— 这就是为什么
        固件仿真扫 KD 全是噪音。
    """
    def __init__(self, G=0.00234):
        self.G = G
        self.err = 0.0

    def reset(self, err0=0.0):
        self.err = err0

    def step(self, left, right, dt):
        diff = left - right
        self.err += -self.G * diff * self.err * dt
        if self.err > ERR_CLAMP:
            self.err = ERR_CLAMP
        if self.err < -ERR_CLAMP:
            self.err = -ERR_CLAMP


# ============================================================================
# 闭环仿真
# ============================================================================
def simulate(step_err, p, G=G_DEFAULT, hold_s=2.5):
    """一次阶跃响应仿真。

    step_err: 初始误差 px（例如 70 模拟直角，10 模拟直线小偏差）

    时序按真车：
      控制环 4ms（ctrl_tick），视觉 20ms 一帧
      视觉帧之间 err 保持上一帧值，derr 也保持 —— 这是 250Hz
      控制 × 50Hz 视觉的真实耦合方式，KD 在视觉帧间重复作用。
    """
    plant = Plant(G=G)
    plant.reset(step_err)

    err = step_err
    prev_visual_err = step_err
    derr_held = 0.0

    series = []          # (t, err, turn)
    t = 0.0
    settle_t = None
    settle_tol = 2.0

    vis_sub = int(round(SIM_DT / CTRL_DT))   # 5 拍 = 20ms
    n = 0

    while t < hold_s:
        left, right, turn = control_step(err, derr_held, p)
        series.append((t, err, turn))

        plant.step(left, right, CTRL_DT)
        t += CTRL_DT
        n += 1

        # 视觉帧到达：采样新 err，算 derr
        if n >= vis_sub:
            n = 0
            new_err = plant.err
            d = new_err - prev_visual_err
            if d > KD_DERR_MAX:
                d = KD_DERR_MAX
            if d < -KD_DERR_MAX:
                d = -KD_DERR_MAX
            derr_held = d
            prev_visual_err = new_err
            err = new_err

        # 稳定检测（用真实车体状态，不是控制环缓存值）
        if t > 0.3:
            recent = [e for (tt, e, _) in series if tt > t - 0.30]
            if recent and all(abs(e) <= settle_tol for e in recent):
                if settle_t is None:
                    settle_t = t

    if settle_t is None:
        settle_t = hold_s

    errs = [e for (_, e, _) in series]
    turns = [tr for (_, _, tr) in series]
    sign0 = 1 if step_err >= 0 else -1
    over = 0.0
    crossed = False
    for e in errs:
        sg = 1 if e >= 0 else -1
        if sg != sign0:
            crossed = True
        if crossed and abs(e) > over:
            over = abs(e)

    tail = errs[-max(1, len(errs) // 8):]
    return series, dict(
        peak=max(abs(e) for e in errs),
        over_px=over,
        over_pct=over / max(abs(step_err), 1e-9) * 100.0,
        settle=settle_t,
        final=sum(abs(e) for e in tail) / len(tail),
        turn_max=max(abs(tr) for tr in turns),
        turn_reverse=min(turns) if sign0 > 0 else max(turns),
    )


def score(m, is_corner):
    s = 0.0
    s -= 15.0 * m['final']
    s -= 60.0 * m['settle']
    s -= 0.35 * m['over_pct']
    if is_corner and m['peak'] > 100 and m['final'] > 20:
        s -= 500.0
    return s


# ============================================================================
# 从真车日志标定 tau
# ============================================================================
def fit_gain(log_path):
    """从真车日志重新标定乘法增益 G。

    模型：d_err/dt = -G * (left - right) * err
    只取普通循线段（state=0）、|err| 在 8~95、|left-right|>300 的帧对。
    """
    rows = []
    with open(log_path, encoding='utf-8') as f:
        r = csv.reader(f)
        hdr = next(r)
        ix = {n: i for i, n in enumerate(hdr)}
        for p in r:
            try:
                rows.append(dict(
                    t=float(p[ix['t']]),
                    L=float(p[ix['tgtL']]),
                    R=float(p[ix['tgtR']]),
                    err=float(p[ix['err']]) / 10.0,
                    st=int(p[ix['state']]),
                ))
            except (ValueError, IndexError):
                continue

    gs = []
    for a, b in zip(rows, rows[1:]):
        dt = b['t'] - a['t']
        if dt < 0.02 or dt > 0.12:
            continue
        if a['st'] != 0 or b['st'] != 0:
            continue
        e = a['err']
        d = a['L'] - a['R']
        if abs(e) < 8 or abs(e) > 95 or abs(d) < 300:
            continue
        de = (b['err'] - a['err']) / dt
        if e * de >= 0:      # 只在误差衰减时算
            continue
        g = (-de) / (d * e)
        if 1e-5 < g < 0.05:
            gs.append(g)

    if not gs:
        return None, 0
    gs.sort()
    return gs[len(gs) // 2], len(gs)


# ============================================================================
# main
# ============================================================================
def main():
    ap = argparse.ArgumentParser(description='离线闭环仿真扫转向参数')
    ap.add_argument('--sweep', nargs='+', metavar='KEY',
                    help='kd / kp-cr / kp-ln / speed，后跟一组值')
    ap.add_argument('--G', type=float, default=G_DEFAULT,
                    help='乘法增益，默认 %.5f' % G_DEFAULT)
    ap.add_argument('--fit', default='', help='从真车日志重新标定 G')
    ap.add_argument('--step', type=float, default=70.0, help='阶跃幅值 px')
    ap.add_argument('--plot', action='store_true', help='画曲线')
    a = ap.parse_args()

    G = a.G
    if a.fit:
        if not os.path.exists(a.fit):
            print('日志不存在: %s' % a.fit)
            return 1
        g_fit, n = fit_gain(a.fit)
        if g_fit is not None:
            G = g_fit
            print('从日志标定 G = %.5f（%d 个样本）' % (G, n))
        else:
            print('日志里没找到可用样本，用默认 G=%.5f' % G_DEFAULT)

    p = dict(BASE)

    if not a.sweep:
        # 默认扫 KD
        vals = [0, 10, 20, 30, 40, 50, 60, 80]
        key = 'kd_cr'
        label = 'KD'
    else:
        keymap = {'kd': 'kd_cr', 'kp-cr': 'kp_cr', 'kp-ln': 'kp_ln',
                  'speed': 'speed'}
        if len(a.sweep) < 2 or a.sweep[0] not in keymap:
            print('--sweep 用法: kd/kp-cr/kp-ln/speed 后跟一组值')
            return 1
        key = keymap[a.sweep[0]]
        label = a.sweep[0].upper()
        vals = []
        for v in a.sweep[1:]:
            try:
                vals.append(float(v))
            except ValueError:
                pass

    # Normalize kp values: KP_LN/KP_CR are passed as display value (30.0)
    print()
    print('  闭环仿真  G=%.5f  阶跃=%.0fpx  Speed=%.0f'
          % (G, a.step, p['speed']))
    print('  基线: KP_LN=%.1f KP_CR=%.1f KD=%.0f TMAX=%.0f'
          % (p['kp_ln'], p['kp_cr'], p['kd_cr'], p['tmax']))
    print()
    print('  %-8s %8s %10s %10s %10s %10s' %
          (label, '超调px', '超调%', '稳定s', '末段px', 'turn最反'))
    print('  ' + '-' * 62)

    results = []
    for v in vals:
        pp = dict(p)
        pp[key] = v
        series, m = simulate(a.step, pp, G=G)
        sc = score(m, a.step >= 50)
        results.append((v, m, sc))
        print('  %-8.1f %8.1f %9.1f%% %10.3f %10.2f %10.0f'
              % (v, m['over_px'], m['over_pct'], m['settle'],
                 m['final'], m['turn_reverse']))

    best = max(results, key=lambda x: x[2])
    cur = [r for r in results if abs(r[0] - p.get(key, -1)) < 1e-6]
    print()
    print('  最优 %s = %.1f' % (label, best[0]))
    if cur:
        print('  当前 %s = %.1f  (排名 %d/%d)'
              % (label, cur[0][0],
                 1 + sorted(results, key=lambda x: -x[2]).index(cur[0]),
                 len(results)))

    if a.plot:
        pp = dict(p)
        series, m = simulate(a.step, pp, G=G)
        plot(series, a.step)
    return 0


def plot(series, step):
    width, rows = 64, 13
    errs = [e for (_, e, _) in series]
    lo, hi = min(min(errs), -1.0), max(max(errs), 1.0)
    span = hi - lo if hi - lo > 1e-9 else 1.0
    n = len(series)
    grid = [[' '] * width for _ in range(rows)]
    for c in range(width):
        i = int(c * (n - 1) / max(width - 1, 1))
        r = int((hi - errs[i]) / span * (rows - 1))
        r = max(0, min(rows - 1, r))
        grid[r][c] = '*'
    zr = max(0, min(rows - 1, int(hi / span * (rows - 1))))
    for c in range(width):
        if grid[zr][c] == ' ':
            grid[zr][c] = '-'
    print()
    print('  err (阶跃 %.0fpx)' % step)
    for r in range(rows):
        lab = ('%7.1f' % hi if r == 0 else
               '%7.1f' % lo if r == rows - 1 else
               '%7.1f' % 0.0 if r == zr else '')
        print('  %-8s|%s' % (lab, ''.join(grid[r])))
    print('          +' + '-' * width)
    print('          0s%57.2fs' % series[-1][0])


if __name__ == '__main__':
    sys.exit(main())
