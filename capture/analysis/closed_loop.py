# -*- coding: utf-8 -*-
"""闭环调参仿真：复刻 ctrl_tick 的控制律，预测改参数后超调/稳定时间怎么变。

为什么需要它：
    实车上试一组参数要跑一圈，撞了还得捡车。这个脚本用固件同一套控制律
    （分段 KP、KD 门控、TMAX 限幅、差速合成）把车体响应算出来，
    先在电脑上把参数扫一遍，实车只验证最优的那一两组。

模型可信度：
    - 控制律是逐行照抄 ctrl.c 的 ctrl_tick()，不是近似
    - 视觉增益是实测的：把 dataset_new 的直道图整体平移 d 像素，
      err 精确变化 d（见图集实测，8 张直道帧全部一致）
    - 车体是一阶惯性响应，时间常数 tau 需要实测（见 --help）

用法：
    py -3 capture/analysis/closed_loop.py
    py -3 capture/analysis/closed_loop.py --err 60 --kp-cr 350 --kd-cr 20
    py -3 capture/analysis/closed_loop.py --sweep kd 0 10 20 40 80
    py -3 capture/analysis/closed_loop.py --sweep kp-cr 150 250 350 500
    py -3 capture/analysis/closed_loop.py --calibrate
"""
import argparse
import sys


# ============================================================================
# 固件参数（和代码里的值保持一致，改之前先看 ctrl.h / tune.c）
# ============================================================================
CTRL_PERIOD_MS = 4          # TIM7 中断周期，ctrl.h
VISION_PERIOD_MS = 20       # 视觉帧率 50Hz

TURN_ERR_LO = 12.0          # ctrl.h CTRL_TURN_ERR_LO：分段增益下拐点
TURN_ERR_HI = 60.0          # ctrl.h CTRL_TURN_ERR_HI：分段增益上拐点
KD_GATE_LO = 5.0            # ctrl.h CTRL_KD_GATE_LO：Kd 门控下沿
KD_GATE_HI = 12.0           # ctrl.h CTRL_KD_GATE_HI：Kd 门控上沿
KD_DERR_MAX = 25.0          # ctrl.h CTRL_KD_DERR_MAX：帧差限幅
TURN_DEAD_ZONE = 1.5        # ctrl.h CTRL_TURN_DEAD_ZONE：死区
ERR_CLAMP = 110.0           # ctrl.c：err 硬限幅

# tune.c 出厂默认（存储值 -> 实际值要乘 g_tune_scale）
DEFAULT = dict(
    kp_ln=1.40,             # TUNE_KP_LO  存储 140 x 0.1
    kp_cr=3.50,             # TUNE_KP_HI  存储 350 x 0.1
    kd_cr=0.0,              # TUNE_KD_CORNER 存储 0 x 1
    tmax=2200.0,            # TUNE_TURN_MAX  存储 2200
    speed=2200.0,           # TUNE_CRUISE    存储 2200
)


# ============================================================================
# 控制律：逐行复刻 ctrl.c 的 ctrl_tick()
# ============================================================================
def kp_of(err, kp_ln, kp_cr):
    """分段增益：|err| 在 LO 和 HI 之间线性插值。见 ctrl_turn_kp()。"""
    a = abs(err)
    if a <= TURN_ERR_LO:
        return kp_ln
    if a >= TURN_ERR_HI:
        return kp_cr
    return kp_ln + (kp_cr - kp_ln) * (a - TURN_ERR_LO) / (TURN_ERR_HI - TURN_ERR_LO)


def kd_weight(a_err, b_err):
    """Kd 门控：max(|err|,|d_err|) 在 GATE_LO 和 GATE_HI 之间线性开。"""
    g = max(a_err, b_err)
    if g >= KD_GATE_HI:
        return 1.0
    if g > KD_GATE_LO:
        return (g - KD_GATE_LO) / (KD_GATE_HI - KD_GATE_LO)
    return 0.0


def control_tick(err, derr, p):
    """一拍控制。返回 (turn, 左轮, 右轮)。

    固件里是 turn = PID_Calc(&pid, 0.0f, err)，PID 内部 e = 0 - err = -err，
    位置式 out = Kp * e，所以 turn = -Kp * err。
    符号：err > 0 -> turn < 0 -> left = base - turn 变大（左轮快）-> 车右转。
    """
    # 死区在 PID_Calc 内部先作用在 e 上，所以判据是 |e| = |err|
    e = -err
    if abs(e) < TURN_DEAD_ZONE:
        e = 0.0

    kp = kp_of(err, p['kp_ln'], p['kp_cr'])
    turn = kp * e
    turn = -turn                     # out 取反回 turn 方向

    # out_max：至少等于巡航速度，保证内轮能到 0
    om = max(p['tmax'], p['speed'])
    if turn > om:
        turn = om
    if turn < -om:
        turn = -om

    # Kd 阻尼：derr 在视觉帧之间是保持的，所以这一项每个控制拍都会加
    # （这是当前固件的真实行为，不是仿真简化）
    if p['kd_cr'] > 0.0:
        w = kd_weight(abs(err), abs(derr))
        if w > 0.0:
            turn -= p['kd_cr'] * w * derr

    # turn_lim：差速上限
    turn_lim = max(0.0, p['speed'])
    tl = max(p['tmax'], p['speed'])
    if turn_lim > tl:
        turn_lim = tl
    if turn > turn_lim:
        turn = turn_lim
    if turn < -turn_lim:
        turn = -turn_lim

    left = p['speed'] - turn
    right = p['speed'] + turn
    if left < 0.0:
        left = 0.0
    if right < 0.0:
        right = 0.0
    return turn, left, right


# ============================================================================
# 车体模型
# ============================================================================
def simulate(err0, p, seconds=2.0, tau=None, k_lat=None, k_head=None):
    """闭环仿真。

    err0    初始误差（px），对应"车在赛道上被推开多少"
    tau     轮速指令 -> 实际轮速的一阶时间常数（s）
    k_lat   车横移 1cm，err 变化多少 px
    k_head  车头转 1 度，err 变化多少 px

    返回逐拍记录 list[dict]
    """
    tau = tau if tau is not None else 0.06
    k_lat = k_lat if k_lat is not None else 2.7
    k_head = k_head if k_head is not None else 1.5

    dt = CTRL_PERIOD_MS / 1000.0
    n_vis = VISION_PERIOD_MS // CTRL_PERIOD_MS

    # 车体状态（物理量）
    x_cm = 0.0          # 横向偏移，右为正
    th_deg = 0.0        # 车头朝向，右转为正
    v_l = p['speed']    # 实际轮速（RPM），一阶跟随指令
    v_r = p['speed']

    # 视觉状态
    # err 是视觉算出来的量，它由两个物理状态决定：横向偏移和车头朝向。
    # 初始误差必须落到物理状态上，不能只塞给 err_vis（下一拍就被覆盖）。
    err_vis = err0
    err_prev_vis = err0
    derr = 0.0
    if k_head > 1e-9:
        th_deg = 0.7 * err0 / k_head
    if k_lat > 1e-9:
        x_cm = 0.3 * err0 / k_lat

    out = []
    n = int(seconds / dt)
    for k in range(n):
        # ---- 每 n_vis 拍更新一次视觉 ----
        if k % n_vis == 0:
            err_raw = k_lat * x_cm + k_head * th_deg
            if err_raw > ERR_CLAMP:
                err_raw = ERR_CLAMP
            if err_raw < -ERR_CLAMP:
                err_raw = -ERR_CLAMP
            if k > 0:
                d = err_raw - err_prev_vis
                if d > KD_DERR_MAX:
                    d = KD_DERR_MAX
                if d < -KD_DERR_MAX:
                    d = -KD_DERR_MAX
                derr = d
            else:
                derr = 0.0
            err_prev_vis = err_raw
            err_vis = err_raw

        # ---- 控制拍 ----
        turn, cmd_l, cmd_r = control_tick(err_vis, derr, p)

        # ---- 轮速一阶跟随 ----
        alpha = dt / max(tau, 1e-6)
        if alpha > 1.0:
            alpha = 1.0
        v_l += (cmd_l - v_l) * alpha
        v_r += (cmd_r - v_r) * alpha

        # ---- 差速 -> 角速度 + 线速度 ----
        # v_cm_s：巡航时多少 cm/s，由 --speed-cm-s 标定
        rpm_to_cms = p['speed_cm_s'] / max(p['speed'], 1.0)
        v_cms = (v_l + v_r) * 0.5 * rpm_to_cms
        w_dps = (v_r - v_l) * rpm_to_cms / max(p['wheelbase'], 1e-6) * 57.29578

        th_deg += w_dps * dt
        x_cm += v_cms * (th_deg * 0.0174533) * dt

        out.append(dict(
            t=k * dt, err=err_vis, derr=derr, turn=turn,
            left=cmd_l, right=cmd_r, vl=v_l, vr=v_r,
            x=x_cm, th=th_deg, kp=kp_of(err_vis, p['kp_ln'], p['kp_cr']),
        ))
    return out


# ============================================================================
# 指标
# ============================================================================
def metrics(trace, tol=2.0):
    errs = [abs(r['err']) for r in trace]
    peak = max(errs)
    e0 = errs[0] if errs and errs[0] > 1e-9 else max(peak, 1.0)

    # 过零后的反向最大值 = 超调
    over = 0.0
    crossed = False
    sign0 = 1.0 if trace[0]['err'] >= 0 else -1.0
    for r in trace:
        s = 1.0 if r['err'] >= 0 else -1.0
        if s != sign0:
            crossed = True
        if crossed:
            if abs(r['err']) > over:
                over = abs(r['err'])

    # 稳定时间：之后一直落在 tol 里
    settle = trace[-1]['t']
    for i in range(len(trace) - 1, -1, -1):
        if abs(trace[i]['err']) > tol:
            settle = trace[i + 1]['t'] if i + 1 < len(trace) else trace[-1]['t']
            break
    else:
        settle = 0.0

    return dict(
        peak=peak,
        overshoot_pct=(over / e0 * 100.0) if e0 > 0 else 0.0,
        overshoot_px=over,
        settle=settle,
        final=errs[-1],
        max_l=max(r['left'] for r in trace),
        min_r=min(r['right'] for r in trace),
    )


GRADE = [
    (10.0, 0.30, 2.0, '优秀'),
    (25.0, 0.45, 3.0, '合格'),
    (45.0, 0.80, 5.0, '勉强'),
]


def grade(m):
    for o, s, f, name in GRADE:
        if m['overshoot_pct'] <= o and m['settle'] <= s and m['final'] <= f:
            return name
    return '不合格'


# ============================================================================
# 输出
# ============================================================================
def show(trace, m, title):
    print(title)
    print('  超调 %5.1f%% (%4.1fpx)   稳定时间 %5.3fs   稳态|err| %4.1fpx   评级 %s'
          % (m['overshoot_pct'], m['overshoot_px'], m['settle'], m['final'], grade(m)))
    print()
    print('    t(s)    err   derr     turn    L轮    R轮    KP   横移(cm)  车头(deg)')
    n = len(trace)
    picks = [0, 1, 2, 3, 5, 10, 20, 40, 80, 120, 200, 300, 400, 500]
    for i in picks:
        if i >= n:
            break
        r = trace[i]
        print('  %5.3f %6.1f %6.1f %8.0f %6.0f %6.0f %5.1f %+9.2f %+10.2f'
              % (r['t'], r['err'], r['derr'], r['turn'], r['left'], r['right'],
                 r['kp'], r['x'], r['th']))
    print()


def ascii_plot(trace, width=64, rows=13):
    errs = [r['err'] for r in trace]
    lo = min(min(errs), -1.0)
    hi = max(max(errs), 1.0)
    span = hi - lo if hi - lo > 1e-9 else 1.0
    n = len(trace)
    grid = [[' '] * width for _ in range(rows)]
    for c in range(width):
        i = int(c * (n - 1) / max(width - 1, 1))
        e = errs[i]
        r = int((hi - e) / span * (rows - 1))
        grid[r][c] = '*'
    zero_r = int((hi - 0.0) / span * (rows - 1))
    for c in range(width):
        if grid[zero_r][c] == ' ':
            grid[zero_r][c] = '-'
    print('  err')
    for r in range(rows):
        label = ''
        if r == 0:
            label = '%6.1f' % hi
        elif r == rows - 1:
            label = '%6.1f' % lo
        elif r == zero_r:
            label = '%6.1f' % 0.0
        print('  %-7s|%s' % (label, ''.join(grid[r])))
    print('         +' + '-' * width)
    print('          0s%54s%.2fs' % ('', trace[-1]['t']))
    print()


# ============================================================================
# 标定说明
# ============================================================================
def calibrate_text():
    print(__doc__)
    print("""
====================== 三个标定量 ======================

1. speed_cm_s —— 巡航时车速（最重要的一个）
   做法：车跑 Speed=2200 走直线，秒表掐 1 秒，量起点到终点距离。
   默认 200cm/s 是估的，测出来填 --speed-cm-s。
   这个值不影响"超调百分比"的定性结论，但影响"稳定时间"的绝对值。

2. tau —— 轮速指令到实际轮速的时间常数
   做法：VOFA 看 v0(tgtL) 和 v2(actL) 两条曲线，从 0 爬到 63% 用了几秒。
   默认 0.06s，加速性好的电机就是几十毫秒量级。

3. k_lat / k_head —— 视觉增益
   k_lat：车横移 1cm，err 变多少 px
       实测：dataset_new 直道帧整体平移 d 像素，err 正好变化 d。
       但这是"图像平移"的增益，不是"物理横移"的增益。
       换算要乘 px/cm（图像比例尺）。
   k_head：车头转 1 度，err 变多少 px
       包含 dx 项和斜率项两部分，默认 1.5。
   不标定也能用：增益错了，最优参数的比例会变，但"KD 大会更平、KP 大会更快"
   这个趋势是对的。

====================== 当前固件的一个特性 ======================

KP 是分段的：|err|<=12 用 KP_LN，>=60 用 KP_CR，中间线性插值。
所以：
  - 直线调 KP_LN（err 只有 1~10px）
  - 直角/钝角调 KP_CR（err 是 20~110px）
  - 20~60px 的区间两种都会影响

KD 的门控：max(|err|,|d_err|) 在 5~12px 之间渐开，<5 完全关。
所以直道上 KD 基本不参与，不会让直道发抖。

注意：derr 在视觉帧之间（20ms）是保持的，而控制跑 250Hz，
所以 KD 每一项会连续作用 5 个控制拍。KD_CR 的实际效果约为标称值的 5 倍。
""")


# ============================================================================
# main
# ============================================================================
def build_params(a):
    p = dict(DEFAULT)
    p['kp_ln'] = a.kp_ln
    p['kp_cr'] = a.kp_cr
    p['kd_cr'] = a.kd_cr
    p['tmax'] = a.tmax
    p['speed'] = a.speed
    p['speed_cm_s'] = a.speed_cm_s
    p['wheelbase'] = a.wheelbase
    return p


def main():
    ap = argparse.ArgumentParser(
        description='闭环调参仿真：复刻 ctrl_tick 控制律，预测参数改动的影响',
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--err', type=float, default=60.0, help='初始误差 px（直道用小值，直角用 60~100）')
    ap.add_argument('--kp-ln', type=float, default=DEFAULT['kp_ln'], help='直道 P（实际值，不是存储值）')
    ap.add_argument('--kp-cr', type=float, default=DEFAULT['kp_cr'], help='弯道 P（实际值）')
    ap.add_argument('--kd-cr', type=float, default=DEFAULT['kd_cr'], help='大误差微分阻尼（实际值）')
    ap.add_argument('--tmax', type=float, default=DEFAULT['tmax'], help='差速上限 RPM')
    ap.add_argument('--speed', type=float, default=DEFAULT['speed'], help='巡航 RPM')
    ap.add_argument('--speed-cm-s', type=float, default=200.0, help='巡航时车速 cm/s（需实测）')
    ap.add_argument('--wheelbase', type=float, default=24.0, help='轮距 cm')
    ap.add_argument('--seconds', type=float, default=1.5, help='仿真时长 s')
    ap.add_argument('--sweep', nargs='+', metavar='KEY',
                    help='扫参数：kd / kp-ln / kp-cr / speed / err，后面跟一组值')
    ap.add_argument('--calibrate', action='store_true', help='只打印标定说明')
    a = ap.parse_args()

    if a.calibrate:
        calibrate_text()
        return

    # ---- 扫参数模式 ----
    if a.sweep and len(a.sweep) >= 2:
        key = a.sweep[0]
        vals = []
        for v in a.sweep[1:]:
            try:
                vals.append(float(v))
            except ValueError:
                print('跳过非数字: %s' % v)
        if not vals:
            print('--sweep 后面要跟数字')
            return

        field = {'kd': 'kd_cr', 'kp-ln': 'kp_ln', 'kp-cr': 'kp_cr',
                 'speed': 'speed', 'err': 'err', 'tmax': 'tmax'}.get(key)
        if field is None:
            print('可扫的键: kd / kp-ln / kp-cr / speed / tmax / err')
            return

        print('扫 %s，初始 err=%.0f，Speed=%.0f\n' % (key, a.err, a.speed))
        print('  %-10s %8s %9s %9s %8s %5s' % ('值', '超调%', '超调px', '稳定(s)', '稳态px', '评级'))
        print('  ' + '-' * 58)
        for v in vals:
            p = build_params(a)
            err0 = a.err
            if field == 'err':
                err0 = v
            else:
                p[field] = v
            tr = simulate(err0, p, seconds=a.seconds)
            m = metrics(tr)
            print('  %-10.1f %7.1f%% %9.1f %9.3f %8.1f %5s'
                  % (v, m['overshoot_pct'], m['overshoot_px'],
                     m['settle'], m['final'], grade(m)))
        print()
        return

    # ---- 单次仿真 ----
    p = build_params(a)
    tr = simulate(a.err, p, seconds=a.seconds)
    m = metrics(tr)
    title = ('=== 初始 err=%.0f  Speed=%.0f  TMAX=%.0f  KP_LN=%.2f  KP_CR=%.2f  KD_CR=%.0f ==='
             % (a.err, p['speed'], p['tmax'], p['kp_ln'], p['kp_cr'], p['kd_cr']))
    ascii_plot(tr)
    show(tr, m, title)


if __name__ == '__main__':
    main()
