# -*- coding: utf-8 -*-
"""Speed=3500 下的转向能力核算。

外轮可达上限从真车日志实测：act 峰值 4269，取 4300 作封顶。
turn 按 ctrl.c 复刻（含内轮保底 base=max(Speed,|turn|)、TMAX 截断）。
"""
import sys
sys.path.insert(0, 'capture/analysis')
from ctrl_calc import kp_of, TURN_DEAD_ZONE

CAP = 4300.0


def effective(err, kp_cr, speed, tmax=3200.0, kp_ln=30.0):
    e = -err
    if abs(e) < TURN_DEAD_ZONE:
        e = 0.0
    t = kp_of(err, kp_ln, kp_cr) * e
    if t > tmax:
        t = tmax
    if t < -tmax:
        t = -tmax
    base = max(speed, abs(t))
    inner = base - abs(t)
    outer = base + abs(t)
    outer_c = min(outer, CAP)
    eff_turn = (outer_c - inner) / 2.0
    return abs(t), abs(eff_turn), inner, outer, outer_c


def table(title, speeds, kps, tmax):
    print(title)
    print()
    h = ' err |'
    for k in kps:
        h += '  KP_CR=%-2d   |' % k
    print(h)
    print('-' * len(h))
    for err in (40, 50, 60, 70, 80, 92, 110):
        line = '%4d |' % err
        for k in kps:
            want, got, inner, outer, oc = effective(
                float(err), float(k), float(speeds), tmax=tmax)
            if got < want - 0.5:
                line += ' %4.0f(%2.0f%%) |' % (got, 100.0 * got / want)
            else:
                line += '  %4.0f      |' % got
        print(line)
    print()


if __name__ == '__main__':
    print('实测换算：1 out 单位 = 1.126 RPM；外轮封顶取 4300 RPM（日志 act 峰值 4269）')
    print()
    table('Speed=3500  TMAX=3200', 3500, (25, 30, 35, 40, 50), 3200.0)
    table('Speed=3500  TMAX=5000', 3500, (30, 40, 50, 60), 5000.0)
    print('对照：现在这套 Speed=2800 KP_CR=25 TMAX=3200')
    print('  %5s %8s %8s %8s %8s' % ('err', '实际turn', '内轮', '外轮', '外轮损失'))
    for err in (60, 70, 80, 92, 110):
        want, got, inner, outer, oc = effective(float(err), 25.0, 2800.0)
        print('  %5d %8.0f %8.0f %8.0f %8.0f'
              % (err, got, inner, outer, outer - oc))
