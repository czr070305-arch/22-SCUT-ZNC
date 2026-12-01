# -*- coding: utf-8 -*-
"""纯控制律计算器：输入参数，算出这一拍固件会给出的左右轮目标。

它不是什么仿真，没有车体模型、没有时间轴。就是把 ctrl.c 里
ctrl_tick() 从"拿到 err"到"下发左右轮目标"这一段算术逐行复刻出来。
所以只要源码没改，算出来的数和车上跑的完全一致。

能回答的问题：
    - 这组 KP/KD/Speed 下，err=60 时轮子会变成多少
    - turn 有没有撞限幅
    - KD_CR 加到多少会让 turn 反向
    - Speed 改成多少才能把内轮压到 0

不能回答的问题：
    - 超调、稳定时间、会不会画龙（这些要车体动力学，桌面测不了）
    - 转弯半径（要车速标定）

用法:
    py -3 capture/analysis/ctrl_calc.py
    py -3 capture/analysis/ctrl_calc.py --err 60 --kp-cr 350
    py -3 capture/analysis/ctrl_calc.py --err 60 --speed 3000 --kd 20
    py -3 capture/analysis/ctrl_calc.py --err 60 --sweep kp-cr 50 100 200 350 500
    py -3 capture/analysis/ctrl_calc.py --err 60 --sweep speed 1500 2200 3000
    py -3 capture/analysis/ctrl_calc.py --matrix
"""
import argparse
import sys


# ============================================================================
# 固件常量：和 ctrl.h / ctrl.c 一致，改源码后要同步这里
# ============================================================================
TURN_ERR_LO = 12.0          # ctrl.h CTRL_TURN_ERR_LO
TURN_ERR_HI = 60.0          # ctrl.h CTRL_TURN_ERR_HI
KD_GATE_LO = 5.0            # ctrl.h CTRL_KD_GATE_LO
KD_GATE_HI = 12.0           # ctrl.h CTRL_KD_GATE_HI
KD_DERR_MAX = 25.0          # ctrl.h CTRL_KD_DERR_MAX
TURN_DEAD_ZONE = 1.5        # ctrl.h CTRL_TURN_DEAD_ZONE
INNER_WHEEL_MIN = 0.0       # ctrl.h CTRL_INNER_WHEEL_MIN_RPM
CRUISE_MIN = 600.0          # ctrl.h CTRL_CRUISE_MIN
CRUISE_MAX = 3000.0         # ctrl.h CTRL_CRUISE_MAX
ERR_CLAMP = 110.0           # ctrl.c 里 err 的硬限幅（视觉侧）
WHEEL_MIN = 520.0           # ctrl.h CTRL_WHEEL_MIN_RPM

# tune.c 出厂默认（存储值 x g_tune_scale），2026-12-01 对齐 Speed=2800
DEFAULT = dict(
    kp_ln=30.0,     # 存储 300 x 0.1
    kp_cr=25.0,     # 存储 250 x 0.1
    kd_cr=40.0,     # 存储 40  x 1
    tmax=3200.0,    # 存储 3200
    speed=2800.0,   # 存储 2800 = TUNE_CRUISE
)


def kp_of(err, kp_ln, kp_cr):
    """分段增益，逐行对应 ctrl.c 的 ctrl_turn_kp()。"""
    a = abs(err)
    if a <= TURN_ERR_LO:
        return kp_ln
    if a >= TURN_ERR_HI:
        return kp_cr
    return kp_ln + (kp_cr - kp_ln) * (a - TURN_ERR_LO) / (TURN_ERR_HI - TURN_ERR_LO)


def kd_weight(a_err, d_err):
    """Kd 门控，逐行对应 ctrl.c 里阻尼那一段。"""
    g = a_err if a_err > d_err else d_err
    if g >= KD_GATE_HI:
        return 1.0
    if g > KD_GATE_LO:
        return (g - KD_GATE_LO) / (KD_GATE_HI - KD_GATE_LO)
    return 0.0


def compute(err, derr, kp_ln, kp_cr, kd_cr, tmax, speed):
    """复刻 ctrl_tick() 里从 err 到左右轮目标的全部算术。

    返回 dict，每一场都是固件里真实存在的一个中间量。
    """
    out = {}

    out['fb'] = err                       # ctrl.c: float fb = err
    out['derr'] = derr

    # ---- PID_Calc(&pid, 0, fb)，位置式 ----
    e = 0.0 - err                         # pid.c: p->err = target - feedback
    if abs(e) < TURN_DEAD_ZONE:           # pid.c: 死区
        e = 0.0
    out['e'] = e

    kp = kp_of(err, kp_ln, kp_cr)
    out['kp'] = kp
    out['pos_term'] = kp * e              # pid.c: Kp * err （Ki=0, Kd=0）

    # ---- out_max：固件里直接 out_max = TMAX（2026-12-01 已去掉 max(cruise)） ----
    om = tmax
    out['out_max'] = om

    turn = kp * e
    if turn > om:
        turn = om
    if turn < -om:
        turn = -om
    out['turn_after_pid'] = turn

    # ---- Kd 阻尼 ----
    kd_term = 0.0
    w = 0.0
    if kd_cr > 0.0:
        w = kd_weight(abs(err), abs(derr))
        kd_term = -kd_cr * w * derr
        turn += kd_term
    out['kd_weight'] = w
    out['kd_term'] = kd_term
    out['turn_after_kd'] = turn

    # ---- 内轮保底：base = max(Speed, |turn|)，只走正常循线分支 ----
    # 效果：|turn| 超过 Speed 时抬 base，让内轮保持 0（半径 = 轮距/2）
    base = speed
    if abs(turn) > base:
        base = abs(turn)
    if base < WHEEL_MIN:
        base = WHEEL_MIN
    out['base'] = base

    # ---- turn_lim = min(base - INNER_MIN, TMAX) ----
    # base 已被 |turn| 抬高，所以 |turn| <= base，turn_lim 基本永远不卡
    turn_lim = base - INNER_WHEEL_MIN
    if turn_lim < 0.0:
        turn_lim = 0.0
    tl = tmax
    if turn_lim > tl:
        turn_lim = tl
    out['turn_lim'] = turn_lim
    out['tmax_active'] = (turn_lim >= tl)   # True 表示 TMAX 在截 turn

    if turn > turn_lim:
        turn = turn_lim
    if turn < -turn_lim:
        turn = -turn_lim
    out['turn'] = turn

    # ---- 差速合成 ----
    left = base - turn
    right = base + turn
    if left < 0.0:
        left = 0.0
    if right < 0.0:
        right = 0.0
    out['left'] = left
    out['right'] = right
    out['sat'] = (abs(turn) >= turn_lim - 1e-6)

    return out


def fmt_row(r, tag):
    flags = []
    if r['sat']:
        flags.append('限幅')
    if abs(r['e']) < 1e-9 and abs(r['fb']) > 0:
        flags.append('死区')
    return ('  %-12s err=%6.1f kp=%5.2f  turn=%8.1f  L=%6.0f R=%6.0f  %s'
            % (tag, r['fb'], r['kp'], r['turn'], r['left'], r['right'],
               ' '.join(flags)))


def show_detail(err, derr, kp_ln, kp_cr, kd_cr, tmax, speed):
    r = compute(err, derr, kp_ln, kp_cr, kd_cr, tmax, speed)

    print('  输入')
    print('    err = %.1f   d_err = %.1f' % (err, derr))
    print('    KP_LN = %.2f   KP_CR = %.2f   KD_CR = %.1f' % (kp_ln, kp_cr, kd_cr))
    print('    Speed = %.0f   TMAX = %.0f' % (speed, tmax))
    print()
    print('  中间量')
    print('    PID 内部 e         = %8.1f   (target 0 - feedback err, 过死区 %.1f)'
          % (r['e'], TURN_DEAD_ZONE))
    print('    分段增益 KP        = %8.2f   (|err|=%.0f 在 %.0f~%.0f 区间)'
          % (r['kp'], abs(err), TURN_ERR_LO, TURN_ERR_HI))
    print('    P 项 Kp*e          = %8.1f' % r['pos_term'])
    print('    out_max            = %8.0f   (固件直接取 TMAX)' % r['out_max'])
    print('    Kd 门控权重        = %8.2f   (max(|err|,|derr|)=%.0f 在 %.0f~%.0f)'
          % (r['kd_weight'], max(abs(err), abs(derr)), KD_GATE_LO, KD_GATE_HI))
    print('    Kd 项              = %8.1f' % r['kd_term'])
    print('    base               = %8.0f   (max(Speed, |turn|)，Speed=%.0f)'
          % (r['base'], speed))
    print('    turn_lim           = %8.0f   %s'
          % (r['turn_lim'],
             '(TMAX 在截 turn)' if r['tmax_active'] else '(TMAX 未生效)'))
    print()
    print('  输出')
    print('    turn               = %8.1f %s'
          % (r['turn'], '<-- 撞限幅' if r['sat'] else ''))
    print('    左轮 left          = %8.0f' % r['left'])
    print('    右轮 right         = %8.0f' % r['right'])
    print('    差速 = right-left  = %8.0f' % (r['right'] - r['left']))
    print()


def show_matrix(kp_ln, kp_cr, kd_cr, tmax, speed):
    """err 从 2 扫到 110，看每档的 turn / 左右轮 / 是否饱和。"""
    print('  err 扫描（Speed=%.0f  TMAX=%.0f  KP_LN=%.2f  KP_CR=%.2f  KD=%.1f  derr=0）'
          % (speed, tmax, kp_ln, kp_cr, kd_cr))
    print()
    print('  %6s %6s %8s %8s %8s %8s %6s' %
          ('err', 'KP', 'turn', 'L', 'R', '差速', '备注'))
    print('  ' + '-' * 62)
    for err in [2, 5, 8, 12, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110]:
        r = compute(float(err), 0.0, kp_ln, kp_cr, kd_cr, tmax, speed)
        note = []
        if r['sat']:
            note.append('限幅')
        if abs(r['e']) < 1e-9:
            note.append('死区')
        print('  %6d %6.2f %8.1f %8.0f %8.0f %8.0f  %s'
              % (err, r['kp'], r['turn'], r['left'], r['right'],
                 r['right'] - r['left'], ' '.join(note)))
    print()


def main():
    ap = argparse.ArgumentParser(
        description='纯控制律计算器：算出一拍固件会给出的左右轮目标',
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--err', type=float, default=60.0, help='误差 px')
    ap.add_argument('--derr', type=float, default=0.0, help='帧差 px（默认 0，算稳态）')
    ap.add_argument('--kp-ln', type=float, default=DEFAULT['kp_ln'], help='直道 P 实际值')
    ap.add_argument('--kp-cr', type=float, default=DEFAULT['kp_cr'], help='弯道 P 实际值')
    ap.add_argument('--kd', type=float, default=DEFAULT['kd_cr'], help='KD_CR 实际值')
    ap.add_argument('--tmax', type=float, default=DEFAULT['tmax'], help='TMAX 存储值')
    ap.add_argument('--speed', type=float, default=DEFAULT['speed'], help='Speed 巡航 RPM')
    ap.add_argument('--sweep', nargs='+', metavar='KEY',
                    help='扫参数：kp-ln / kp-cr / kd / speed / tmax / err，后跟一组值')
    ap.add_argument('--matrix', action='store_true', help='扫 err 2~110 的完整表格')
    ap.add_argument('--kd-sign', action='store_true',
                    help='专门看 KD 在下降沿的作用（err 从上一值掉到当前值）')
    a = ap.parse_args()

    if a.sweep and len(a.sweep) >= 2:
        key = a.sweep[0]
        vals = []
        for v in a.sweep[1:]:
            try:
                vals.append(float(v))
            except ValueError:
                pass
        if not vals:
            print('--sweep 后面要跟数字')
            return
        field = {'kp-ln': 'kp_ln', 'kp-cr': 'kp_cr', 'kd': 'kd_cr',
                 'speed': 'speed', 'tmax': 'tmax', 'err': 'err'}.get(key)
        if field is None:
            print('可扫的键: kp-ln / kp-cr / kd / speed / tmax / err')
            return

        print('扫 %s  (err=%.0f d_err=%.1f  Speed=%.0f TMAX=%.0f)'
              % (key, a.err, a.derr, a.speed, a.tmax))
        print()
        print('  %-10s %6s %8s %8s %8s %8s %6s' %
              ('值', 'KP', 'turn', 'L', 'R', '差速', '备注'))
        print('  ' + '-' * 62)
        for v in vals:
            kw = dict(kp_ln=a.kp_ln, kp_cr=a.kp_cr, kd_cr=a.kd,
                      tmax=a.tmax, speed=a.speed)
            err = a.err
            if field == 'err':
                err = v
            else:
                kw[field] = v
            r = compute(err, a.derr, **kw)
            note = []
            if r['sat']:
                note.append('限幅')
            if abs(r['e']) < 1e-9:
                note.append('死区')
            print('  %-10.1f %6.2f %8.1f %8.0f %8.0f %8.0f  %s'
                  % (v, r['kp'], r['turn'], r['left'], r['right'],
                     r['right'] - r['left'], ' '.join(note)))
        print()
        return

    if a.kd_sign:
        # 下降沿：上一拍 err=60，这一拍 err=0，帧差 -25（被 KD_DERR_MAX 限幅）
        print('  KD 在下降沿的作用（正阶跃 E=60 -> E=0）')
        print()
        print('  %-10s %8s %10s %10s %8s %8s' %
              ('KD_CR', 'derr', '门控w', 'Kd项', 'turn', 'L / R'))
        print('  ' + '-' * 58)
        for kd in [0, 5, 10, 20, 30, 50, 80, 150]:
            r = compute(0.0, -KD_DERR_MAX, a.kp_ln, a.kp_cr, kd, a.tmax, a.speed)
            print('  %-10.0f %8.1f %10.2f %10.1f %8.1f  %5.0f / %-5.0f'
                  % (kd, -KD_DERR_MAX, r['kd_weight'], r['kd_term'],
                     r['turn'], r['left'], r['right']))
        print()
        print('  说明：err=0 时 P 项本来就 0，Kd 项直接把 turn 推向反方向。')
        print('  车上这个动作每 20ms 重复一次（derr 在视觉帧之间保持），')
        print('  所以 KD_CR 的实际效果约为表里数值的 5 倍。')
        print()
        return

    if a.matrix:
        show_matrix(a.kp_ln, a.kp_cr, a.kd, a.tmax, a.speed)
        return

    show_detail(a.err, a.derr, a.kp_ln, a.kp_cr, a.kd, a.tmax, a.speed)


if __name__ == '__main__':
    main()
