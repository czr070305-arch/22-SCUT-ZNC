# -*- coding: utf-8 -*-
"""录一圈遥测 + 跑完自动出报告。

为什么不用 telemetry.py 实时看：
    固件 100Hz 发数据，终端一屏 30 行，一秒刷三屏。
    眼睛追不上，而且真正有用的信息（直角误报几次、减速触发几次、
    哪里顿挫）要统计出来才看得见，实时滚屏看不出来。

用法：
    py -3 capture/lap_log.py -p COM11                    # 跑，看到 Ctrl+C 停
    py -3 capture/lap_log.py -p COM11 --auto 30          # 30 秒自动停
    py -3 capture/lap_log.py -p COM11 --report cap.csv   # 只分析已有日志

它会输出：
    - 基础统计：帧数、时长、帧率
    - 直角判据 cdir：触发了几次、每次持续多久、有没有在直道上误报
    - 减速 spd：触发了多少次、平均补偿了多少 RPM
    - 元素状态 state / isle / fork：有没有误判
    - 速度环跟随质量：act 跟 tgt 差多少
    - 异常检测：err 长时间触顶、turn 反复换向（画龙）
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

COLS = ['tgtL', 'tgtR', 'actL', 'actR', 'outL', 'outR',
        'err', 'turn', 'spd', 'state', 'cdir', 'cruise',
        'isle', 'fork', 'mode', 'dfb']

IX = {n: i for i, n in enumerate(COLS)}


# ============================================================================
# 采集
# ============================================================================
def capture(port, baud, seconds, out_path):
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except Exception as e:
        print('打不开串口: %s' % e)
        print('  VOFA+ / telemetry.py / tune_run.py 是不是还开着？')
        return None

    rows = []
    t0 = time.monotonic()
    buf = b''
    print('录制中... Ctrl+C 停止' if seconds <= 0 else '录制 %.0f 秒...' % seconds)
    print('-' * 60)
    try:
        while True:
            now = time.monotonic() - t0
            if 0 < seconds <= now:
                break
            chunk = ser.read(512)
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                raw = raw.strip()
                if not raw or b'CTRL' in raw:
                    continue
                p = raw.decode('ascii', 'replace').split(',')
                if len(p) != len(COLS):
                    continue
                try:
                    v = [int(x) for x in p]
                except ValueError:
                    continue
                rows.append([now] + v)
                if len(rows) % 100 == 0:
                    print('  %5.1fs  %5d 帧  err=%6.1f  cdir=%+d  spd=%3d'
                          % (now, len(rows), v[IX['err']] / 10.0,
                             v[IX['cdir']], v[IX['spd']]))
    except KeyboardInterrupt:
        print()
        print('手动停止。')
    finally:
        ser.close()

    if not rows:
        print('没收到数据。检查串口和固件。')
        return None

    d = os.path.dirname(out_path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    with open(out_path, 'w', encoding='utf-8', buffering=1) as f:
        f.write('t,' + ','.join(COLS) + '\n')
        for r in rows:
            f.write('%.4f,' % r[0] + ','.join(str(x) for x in r[1:]) + '\n')
    print('已保存: %s (%d 帧)' % (out_path, len(rows)))
    return rows


def load(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        f.readline()
        for ln in f:
            p = ln.strip().split(',')
            if len(p) != len(COLS) + 1:
                continue
            try:
                rows.append([float(p[0])] + [int(x) for x in p[1:]])
            except ValueError:
                continue
    return rows


# ============================================================================
# 分析
# ============================================================================
def runs_of(seq):
    """把 (值, 时间) 序列切成连续同值的段。返回 [(值, 起始t, 时长, 帧数)]"""
    out = []
    if not seq:
        return out
    cur = seq[0][0]
    start = seq[0][1]
    cnt = 1
    prev_t = seq[0][1]
    for v, t in seq[1:]:
        if v == cur:
            cnt += 1
            prev_t = t
        else:
            out.append((cur, start, prev_t - start, cnt))
            cur = v
            start = t
            cnt = 1
            prev_t = t
    out.append((cur, start, prev_t - start, cnt))
    return out


def report(rows):
    n = len(rows)
    dur = rows[-1][0] - rows[0][0]
    print()
    print('=' * 66)
    print('  报告')
    print('=' * 66)
    print('  帧数 %d   时长 %.2fs   帧率 %.0f Hz'
          % (n, dur, n / max(dur, 1e-6)))

    # ---- 运行/停车统计 ----
    # 停车时 tgt=0 但视觉还在跑，手拿车转向也会触发 cdir，
    # 混进直角统计会凭空多出"turn 太小没转"的假故障。
    def _moving(r):
        return max(r[1 + IX['tgtL']], r[1 + IX['tgtR']]) > 1000

    nmov = sum(1 for r in rows if _moving(r))
    print()
    print('  [运行时间]')
    print('    在跑 %d 帧 (%.1f%%)   停车/待机 %d 帧 (%.1f%%)'
          % (nmov, 100.0 * nmov / max(n, 1),
             n - nmov, 100.0 * (n - nmov) / max(n, 1)))
    if nmov < n * 0.3:
        print('    [!] 大部分时间车没在跑，下面的统计样本偏少')

    # ---- 直角判据 ----
    # 停车帧的 cdir 一律抹成 0：既不统计，也顺便把连续的 run 切断
    cdir = [((r[1 + IX['cdir']] if _moving(r) else 0), r[0]) for r in rows]
    segs = [s for s in runs_of(cdir) if s[0] != 0]
    print()
    print('  [直角判据 cdir]（只统计车在跑时的触发）')
    if not segs:
        print('    全程没触发 —— 这一圈没跑直角，或者直角全部漏检')
    else:
        durs = [s[2] for s in segs]
        print('    触发 %d 次，平均持续 %.2fs，最长 %.2fs'
              % (len(segs), sum(durs) / len(durs), max(durs)))
        # 连续两次触发间隔 < 0.2s 视作同一个直角（确认门控抖动）
        merged = 1
        for a, b in zip(segs, segs[1:]):
            if b[1] - (a[1] + a[2]) >= 0.2:
                merged += 1
        print('    合并相邻后约 %d 个直角（间隔 >0.2s 才算新的）' % merged)
        short = [s for s in segs if s[2] < 0.06]
        if short:
            print('    [!] %d 次持续时间 <60ms（3 帧以内），可能是误报'
                  % len(short))
        spd_now = [r[1 + IX['spd']] for r in rows if _moving(r)]
        print('    减速触发帧占比 %.0f%%'
              % (100.0 * sum(1 for s in spd_now if s < 100) / max(len(spd_now), 1)))

        # ---- 逐次诊断：这次直角到底转没转 ----
        print()
        print('  [逐次直角] 每次触发时 err 峰值、转向量、是否真的转了')
        print('    %-4s %-8s %-4s %7s %7s %7s %7s %s'
              % ('#', '时间', '方向', 'err峰', 'turn峰', '外轮峰', '左轮', '判定'))
        print('    ' + '-' * 68)
        n_fail = 0
        for k, (v, st, du, cnt) in enumerate(segs, 1):
            win = [r for r in rows if st <= r[0] <= st + du]
            if not win:
                continue
            es = [r[1 + IX['err']] / 10.0 for r in win]
            ts = [r[1 + IX['turn']] for r in win]
            ls = [r[1 + IX['tgtL']] for r in win]
            rs = [r[1 + IX['tgtR']] for r in win]
            e_peak = max(es, key=abs)
            e_start = es[0]
            t_peak = max(ts, key=abs)
            l_lo = min(ls)
            # 外轮 = 左右目标里较大的那个，看有没有撞 CHASSIS_TARGET_MAX
            outer = max(max(ls), max(rs))
            d_err = abs(e_peak - e_start)

            if abs(t_peak) < 200:
                # 同样是"没转"，病因完全不同，必须分开报
                if abs(e_peak) < 25:
                    verdict = 'err 太小 -> 直角没识别出来'
                else:
                    verdict = 'err 够但 turn 被压 -> 查限幅'
                n_fail += 1
            elif d_err < 8:
                verdict = 'err 没继续涨，可能刹住了'
            elif abs(e_peak) > 100:
                verdict = 'err 触顶，力度不够'
            else:
                verdict = '有转向'

            print('    %-4d %-8.2f %-4s %7.1f %7.0f %7.0f %7.0f %s'
                  % (k, st, '+' if v > 0 else '-',
                     e_peak, t_peak, outer, l_lo, verdict))

        print()
        print('  小结: %d 个直角里 %d 个没转成' % (len(segs), n_fail))
        if n_fail:
            print('        看上面那些没转的 err峰：')
            print('          err < 25  -> 视觉没认出直角，调 BIAS/CORNER 参数')
            print('          err > 25  -> 认出来了但转不动，查限幅/速度')

    # ---- 回正质量 / err 跳变 ----
    #
    # 上一版判据只看 |turn|>200 就报"有转向"，从不检查 err 有没有
    # 真的收敛。实测出现过 turn 打了 2600 却来回摆 3 次的情况。
    #
    # 这里用两个独立指标把"参数问题"和"视觉跳变问题"分开：
    #   跳变：单帧 |dErr| 超过物理可能（40ms 内横移 40px 不可能）
    #   振荡：转弯后 err 二次越界、反向过冲
    print()
    print('  [回正质量] 转弯后 err 是否真的收敛（不只看到打出 turn）')
    print('    %-4s %-7s %8s %8s %8s %7s %s'
          % ('#', '时间', '转完耗时', '过冲/px', '二次越界', '跳变', '判断'))
    print('    ' + '-' * 66)

    mv = [r for r in rows if _moving(r)]

    # --- 全局跳变统计：单帧 err 变化超过物理可能 ---
    # 40ms 一帧，车横向速度最多约 1.5 m/s；在 188px 视场、约 0.5m
    # 的覆盖范围内，一帧最多移动 15~20px。门限取 25px。
    JITTER_PX = 25.0
    jit_all = []
    for a, b in zip(mv, mv[1:]):
        if b[0] - a[0] > 0.12:
            continue                      # 隔太久不算相邻帧
        d = b[1 + IX['err']] / 10.0 - a[1 + IX['err']] / 10.0
        if abs(d) >= JITTER_PX:
            jit_all.append((b[0], a[1 + IX['err']] / 10.0,
                            b[1 + IX['err']] / 10.0, d))

    n_jit = len(jit_all)
    if n_jit:
        big = sorted(jit_all, key=lambda z: -abs(z[3]))[:5]
        print('    [!] 检测到 %d 次单帧 err 跳变（>=%.0fpx）：'
              % (n_jit, JITTER_PX))
        for t, e0, e1, d in big:
            print('        t=%5.2fs  err %6.1f -> %6.1f   (d=%+.1f)'
                  % (t, e0, e1, d))
        print('        这是视觉前瞻点在两条候选线之间跳，不是车真的动了。')
        print('        KP/KD 会忠实地把它放大成转向动作，先治跳变再调参。')
    else:
        print('    单帧 err 跳变：无（>=%.0fpx 的都没出现）' % JITTER_PX)

    # --- 每个直角之后 1.5s 的回正质量 ---
    if segs:
        n_osc = 0
        for k, (v, st, du, cnt) in enumerate(segs, 1):
            tend = st + du
            win = [r for r in mv if tend <= r[0] <= tend + 1.5]
            if len(win) < 4:
                print('    %-4d %-7.2f %8s %8s %8s %7s %s'
                      % (k, st, '-', '-', '-', '-', '转弯后数据不足'))
                continue

            es = [r[1 + IX['err']] / 10.0 for r in win]

            # 转完耗时：从窗口起，|err| 第一次稳定 <= 15 的时刻
            settle = None
            for j in range(len(es)):
                if abs(es[j]) <= 15.0 and all(abs(x) <= 20.0 for x in es[j:j + 3]):
                    settle = win[j][0] - tend
                    break

            # 反向过冲：第一次穿过 0 之后的最大反向值
            back = 0.0
            crossed = False
            s0 = 1 if es[0] >= 0 else -1
            for e in es:
                if (e >= 0) != (s0 > 0):
                    crossed = True
                if crossed and abs(e) > abs(back):
                    back = e

            # 二次越界：err 回到 15 以内之后又超过 25
            n_back = 0
            was_in = False
            for e in es:
                if abs(e) <= 15.0:
                    was_in = True
                elif was_in and abs(e) > 25.0:
                    n_back += 1
                    was_in = False

            # 窗口内的跳变次数
            n_j = sum(1 for t, _, _, _ in jit_all if tend <= t <= tend + 1.5)

            if n_j > 0 and n_back > 0:
                verdict = '跳变+振荡，先治跳变'
            elif n_j > 0:
                verdict = '有跳变'
            elif abs(back) > 25.0:
                verdict = '反向过冲过大 -> 加 KD'
            elif settle is None or settle > 0.8:
                verdict = '回正慢 -> 加 KP_CR'
            elif n_back > 0:
                verdict = '二次越界 -> 加 KD'
            else:
                verdict = '干净'

            if n_back or n_j:
                n_osc += 1

            print('    %-4d %-7.2f %8s %8.0f %8d %7d %s'
                  % (k, st,
                     ('%.2fs' % settle) if settle is not None else '>1.5s',
                     back, n_back, n_j, verdict))

        print()
        if n_jit:
            print('    结论：跳变 %d 次，优先处理视觉。' % n_jit)
            print('          临时验证：T=4,30 缩短前瞻，看跳变是否消失。')
        elif n_osc:
            print('    结论：无跳变但有 %d 个直角回正不干净，是增益问题。' % n_osc)
            print('          反向过冲 -> T=2 加 KD；回正慢 -> T=1 加 KP_CR。')
        else:
            print('    结论：所有直角回正干净，转弯和回正都没问题。')

    # ---- 速度 ----
    spd = [r[1 + IX['spd']] for r in rows]
    nslow = sum(1 for s in spd if s < 100)
    print()
    print('  [速度]')
    print('    spd=100 占 %.0f%%   spd<100 占 %.0f%%'
          % (100.0 * (n - nslow) / max(n, 1), 100.0 * nslow / max(n, 1)))
    if nslow:
        vals = [s for s in spd if s < 100]
        print('    减速时平均降到 %d%%（%d 帧）'
              % (sum(vals) / len(vals), len(vals)))

    # ---- 元素误判 ----
    print()
    print('  [元素状态]')
    for name in ('state', 'isle', 'fork'):
        vals = [r[1 + IX[name]] for r in rows]
        nz = sum(1 for v in vals if v != 0)
        mx = max(vals) if vals else 0
        print('    %-6s 非零 %4d 帧 (%4.1f%%)   最大 %d'
              % (name, nz, 100.0 * nz / max(n, 1), mx))

    # ---- 速度环跟随 ----
    print()
    print('  [速度环跟随]  act 相对 tgt 的滞后（只算在跑、目标>300 的帧）')
    for side in ('L', 'R'):
        tgt = [r[1 + IX['tgt' + side]] for r in rows]
        act = [r[1 + IX['act' + side]] for r in rows]
        diffs = [abs(a - t) for a, t in zip(act, tgt) if t > 300]
        if diffs:
            diffs.sort()
            n2 = len(diffs)
            med = diffs[n2 // 2]
            p90 = diffs[int(n2 * 0.9)]
            # 用目标中位数换算相对偏差，停车帧已经排除了
            ref = sorted(t for t in tgt if t > 300)
            ref = ref[len(ref) // 2] if ref else 1
            print('    %s 轮 中位偏差 %4.0f RPM (%.1f%%)  p90 %4.0f (%.1f%%)  max %4.0f'
                  % (side, med, 100.0 * med / max(ref, 1),
                     p90, 100.0 * p90 / max(ref, 1), diffs[-1]))
        else:
            print('    %s 轮 没有目标>300 的帧' % side)

    # ---- 异常 ----
    print()
    print('  [异常检测]')
    errs = [r[1 + IX['err']] / 10.0 for r in rows]
    sat = sum(1 for e in errs if abs(e) >= 109.0)
    if sat:
        print('    [!] err 撞限幅 110px 共 %d 帧 (%.1f%%)'
              % (sat, 100.0 * sat / n))
    else:
        print('    err 没撞限幅（最大 %.1fpx）' % max(abs(e) for e in errs))

    turns = [r[1 + IX['turn']] for r in rows]
    flips = 0
    last = 0
    for t in turns:
        s = 1 if t > 50 else (-1 if t < -50 else 0)
        if s != 0 and last != 0 and s != last:
            flips += 1
        if s != 0:
            last = s
    print('    turn 换向 %d 次（%s）'
          % (flips, '可能画龙' if flips > dur * 8 else '正常'))

    modes = set(r[1 + IX['mode']] for r in rows)
    if modes != {0}:
        print('    [!] 模式码 %s —— 有注入/虚拟小车数据混进来了' % modes)


def main():
    ap = argparse.ArgumentParser(description='录遥测 + 自动分析报告')
    ap.add_argument('-p', '--port', default='', help='串口，如 COM11')
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('-o', '--out', default='', help='CSV 输出路径')
    ap.add_argument('--auto', type=float, default=0,
                    help='录多少秒后自动停（0=一直录到 Ctrl+C）')
    ap.add_argument('--report', default='', help='只分析已有 CSV，不连串口')
    a = ap.parse_args()

    if a.report:
        if not os.path.exists(a.report):
            print('文件不存在: %s' % a.report)
            return 1
        rows = load(a.report)
        if not rows:
            print('文件里没有有效数据')
            return 1
        report(rows)
        return 0

    if not a.port:
        print('要么给 -p COM11 录数据，要么给 --report xxx.csv 分析已有文件')
        return 1

    out = a.out or ('capture/logs/lap_%s.csv'
                    % time.strftime('%Y%m%d_%H%M%S'))
    rows = capture(a.port, a.baud, a.auto, out)
    if rows:
        report(rows)
    return 0


if __name__ == '__main__':
    sys.exit(main())
