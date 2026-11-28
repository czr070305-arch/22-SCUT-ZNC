# -*- coding: utf-8 -*-
"""
island_probe.py - 环岛事件分析器

重点分析"交接"这个环节 —— 出岛动作结束、视觉重新接管的那一刻。
实测表明失败都发生在这里：车头方向对了，但视觉在出口交叉口
看到了内环延续线，一帧打满舵把车拽回去。

每次环岛输出：

  【时序】视觉入环 -> 状态机起点 -> 武装 -> 出岛判定 -> 动作结束
  【角度】入环角度、武装转角、出岛时残差、动作结束时残差
  【交接】交接瞬间的 err / track_x / turn，以及交接后 2 秒的漂移
  【速度】环内倍率、出岛动作倍率与时长、实际行驶距离估算
  【诊断】是否又绕回环内、是否被误判再次入环

用法:
    py -3 capture/island_probe.py -p COM11
    py -3 capture/island_probe.py -p COM11 --csv capture/logs/isle.csv
    py -3 capture/island_probe.py -p COM11 --seconds 120

列定义必须与 task_vofa.c 的 vofa_build_frame() 保持一致（当前 37 列）。
"""
import argparse
import sys
import time

# Windows 终端默认 GBK，中文会乱码。强制 stdout 用 UTF-8。
if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    except Exception:
        pass

try:
    import serial
except ImportError:
    print('需要 pyserial:  py -3 -m pip install pyserial')
    sys.exit(1)

# 列索引，顺序来自 task_vofa.c 的 v[0]..v[36]
IDX = {
    'tgtL': 0, 'tgtR': 1, 'actL': 2, 'actR': 3, 'outL': 4, 'outR': 5,
    'err': 6, 'turn': 7, 'spd': 8, 'state': 9, 'cdir': 10, 'cruise': 11,
    'isle': 12, 'fork': 13, 'exit': 14, 'exit_x': 15, 'exit_hits': 16,
    'track_x': 17, 'prefer': 18, 'side': 19,
    'yaw': 20, 'pitch': 21, 'roll': 22,
    'gx': 23, 'gy': 24, 'gz': 25,
    'bias_x': 26, 'bias_y': 27, 'bias_z': 28, 'temp': 29,
    'ax': 30, 'ay': 31, 'az': 32,
    'ist': 33, 'dyaw': 34, 'arm': 35, 'ion': 36,
}
NCOL = 37

IMG_W = 188                 # 图像宽度，用来判断 track_x 是否偏离中心
IMG_CX = IMG_W // 2
POST_WINDOW_S = 2.0         # 交接后观察多久
DRIFT_WARN_DEG = 60.0      # 交接后转过这么多度：明显被带偏
DRIFT_BAD_DEG = 120.0      # 交接后转过这么多度：基本是绕回内环了
HANDOFF_ERR_WARN = 200     # 交接瞬间 |err| 超过这个：看到错误的线
HANDOFF_TURN_WARN = 1200   # 交接瞬间 |turn| 超过这个：视觉在打满舵
HANDOFF_CX_WARN = 40       # 交接瞬间 track_x 偏离画面中心超过这个


def wrap180(v):
    """把角度折到 -180 ~ 180"""
    while v > 180.0:
        v -= 360.0
    while v < -180.0:
        v += 360.0
    return v


def deg(v100):
    """yaw / dyaw 是 x100 存的，转成度并归一化"""
    return wrap180(v100 / 100.0)


class IslandRun(object):
    """一次完整环岛的事件记录"""

    def __init__(self, t_ion, yaw_ion, side):
        self.t_ion = t_ion          # 视觉报入环
        self.yaw_ion = yaw_ion
        self.side = side            # -1 左 / +1 右

        self.t_start = None         # 状态机进 RUNNING（delta 零点）
        self.yaw_start = None
        self.t_armed = None         # 转过 ISLAND_ENTER_DEG
        self.yaw_armed = None
        self.t_exit = None          # 出岛判定 RUNNING -> AFTER
        self.yaw_exit = None
        self.dyaw_exit = None
        self.err_exit = None
        self.trackx_exit = None
        self.t_done = None          # AFTER 结束 -> IDLE

        # 交接分析（出岛动作结束那一刻）
        self.handoff = None         # dict: err/track_x/turn/yaw/dyaw
        self.post = []              # [(t, yaw, err, track_x)] 交接后的样本
        self.post_deg = 0.0         # 交接后累计转过的角度
        self.post_max_err = 0.0
        self.post_min_trackx = 999
        self.post_max_trackx = -999

        # 速度
        self.scale_run_min = 99.0
        self.scale_run_max = 0.0
        self.scale_after_min = 99.0
        self.scale_after_max = 0.0
        self.after_duration = None

        # 视觉状态
        self.vision_lost = None
        self.reentry_t = None
        self.samples = 0

    # ---------- 派生指标 ----------

    def handoff_err(self):
        """交接时车头相对目标（入环前方向）的残差"""
        if self.handoff is None or self.yaw_start is None:
            return None
        return wrap180(self.handoff['yaw'] - self.yaw_start)

    def exit_err(self):
        """出岛判定时车头相对目标的残差"""
        if self.yaw_exit is None or self.yaw_start is None:
            return None
        return wrap180(self.yaw_exit - self.yaw_start)

    def after_improved(self):
        """出岛动作有没有把误差收小"""
        e = self.exit_err()
        h = self.handoff_err()
        if e is None or h is None:
            return None
        return abs(h) < abs(e)

    # ---------- 报告 ----------

    def report(self, n):
        L = []
        side_name = '左环岛 (side=-1)' if self.side < 0 else '右环岛 (side=+1)'

        L.append('')
        L.append('=' * 66)
        L.append('环岛 #%d    %s' % (n, side_name))
        L.append('=' * 66)

        if self.t_start is None:
            L.append('  [警告] 视觉报了入环，但状态机始终没启动（读不到 yaw？）')
            return '\n'.join(L)

        # ---- 时序 ----
        L.append('【时序】')
        L.append('  视觉入环      t=%.2fs  yaw=%.2f 度' % (self.t_ion, self.yaw_ion))
        L.append('  状态机起点    t=%.2fs  yaw=%.2f 度   （delta 零点）'
                 % (self.t_start, self.yaw_start))
        L.append('    延迟        %.0f 毫秒'
                 % ((self.t_start - self.t_ion) * 1000.0))

        if self.t_armed is not None:
            L.append('  武装          t=%.2fs  已转 %+.2f 度'
                     % (self.t_armed, wrap180(self.yaw_armed - self.yaw_start)))
        else:
            L.append('  武装          [警告] 从未武装')

        if self.t_exit is not None:
            L.append('  出岛判定      t=%.2fs  dyaw=%+.2f 度'
                     % (self.t_exit, self.dyaw_exit))
            L.append('    环内时长    %.2f 秒' % (self.t_exit - self.t_start))
        else:
            L.append('  出岛判定      [警告] 未触发')

        if self.t_done is not None:
            L.append('  动作结束      t=%.2fs  （历时 %.2f 秒）'
                     % (self.t_done, self.t_done - self.t_exit))
        elif self.t_exit is not None:
            L.append('  动作结束      [警告] 抓取结束时还没结束')

        # ---- 角度 ----
        L.append('')
        L.append('【角度】')
        e_err = self.exit_err()
        h_err = self.handoff_err()
        if e_err is not None:
            L.append('  出岛时残差    %+.2f 度   （离入环方向还差这么多）' % e_err)
        if h_err is not None:
            L.append('  交接时残差    %+.2f 度   （动作做完后还差这么多）' % h_err)
        if self.after_improved() is True:
            L.append('  出岛动作      [正常] 把残差收小了 %.2f 度'
                     % (abs(e_err) - abs(h_err)))
        elif self.after_improved() is False:
            L.append('  出岛动作      [警告] 残差反而变大了 %.2f 度'
                     % (abs(h_err) - abs(e_err)))

        # ---- 交接质量（重点）----
        L.append('')
        L.append('【交接质量】  ← 失败通常发生在这里')
        if self.handoff is not None:
            h = self.handoff
            L.append('  交接瞬间      err=%d   track_x=%d   turn=%d'
                     % (h['err'], h['track_x'], h['turn']))
            if abs(h['err']) > HANDOFF_ERR_WARN:
                L.append('    [警告] |err|=%d 过大 —— 视觉接管时就看到了错误的线'
                         % abs(h['err']))
            if abs(h['track_x'] - IMG_CX) > HANDOFF_CX_WARN:
                L.append('    [警告] track_x 偏离画面中心 %d px —— 前瞻点跑偏了'
                         % abs(h['track_x'] - IMG_CX))
            if abs(h['turn']) > HANDOFF_TURN_WARN:
                L.append('    [警告] turn 接近饱和 —— 视觉要打满舵把车拉走')

            if self.post:
                L.append('  交接后 %.1f 秒   累计转过 %.1f 度  （err 峰值 %d）'
                         % (POST_WINDOW_S, self.post_deg, int(self.post_max_err)))
                if self.post_deg > DRIFT_BAD_DEG:
                    L.append('    [警告] 转过 %.0f 度 —— 车被拉回内环又绕起来了'
                             % self.post_deg)
                elif self.post_deg > DRIFT_WARN_DEG:
                    L.append('    [注意] 转过 %.0f 度 —— 车头被带偏，没走直'
                             % self.post_deg)
                else:
                    L.append('    [正常] 车头基本稳定')
                L.append('  交接后 track_x  %d ~ %d  （中心 %d）'
                         % (self.post_min_trackx, self.post_max_trackx, IMG_CX))
        else:
            L.append('  （没抓到交接瞬间的数据）')

        # ---- 速度 ----
        L.append('')
        L.append('【速度】')
        if self.scale_run_max > 0:
            L.append('  环内倍率      %.2f ~ %.2f  （均值估算 %.2f）'
                     % (self.scale_run_min, self.scale_run_max,
                        (self.scale_run_min + self.scale_run_max) / 2.0))
        if self.scale_after_max > 0:
            L.append('  动作期倍率    %.2f ~ %.2f'
                     % (self.scale_after_min, self.scale_after_max))
            if self.after_duration:
                avg = (self.scale_after_min + self.scale_after_max) / 2.0
                L.append('    行驶距离估算  %.0f%% 个巡航单位'
                         % (avg * self.after_duration * 100.0))

        # ---- 异常 ----
        L.append('')
        L.append('【诊断】')
        issues = 0
        if self.vision_lost is not None:
            L.append('  [警告] 视觉在 t=%.2fs 放弃，状态机仍在 RUNNING'
                     % self.vision_lost)
            L.append('         -> 之后完全靠 yaw 判据决定出岛')
            issues += 1
        if self.reentry_t is not None:
            L.append('  [警告] t=%.2fs 又报入环 —— 车没真正开出去'
                     % self.reentry_t)
            issues += 1
        if self.t_exit is None:
            L.append('  [警告] 出岛判定从未触发')
            issues += 1
        if self.t_armed is None:
            L.append('  [警告] 从未武装')
            issues += 1
        if (self.handoff is not None) and (abs(self.handoff['err']) > HANDOFF_ERR_WARN):
            issues += 1
        if self.post_deg > DRIFT_BAD_DEG:
            issues += 1

        if issues == 0:
            L.append('  [正常] 全流程无异常')
        else:
            L.append('  共 %d 项异常' % issues)

        return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', required=True)
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=0, help='0 = 一直抓')
    ap.add_argument('--csv', default='', help='把每一帧写进这个 CSV')
    ap.add_argument('--spike-ratio', type=float, default=1.05,
                    help='base/cruise 超过这个值打印速度突增')
    ap.add_argument('--quiet', action='store_true',
                    help='只打印环岛报告，不打印逐事件')
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except Exception as e:
        print('打不开串口: %s' % e)
        return 1

    print('已连接 %s @ %d' % (args.port, args.baud))
    print('等待环岛事件... (Ctrl-C 停止)')
    print()

    logf = None
    if args.csv:
        logf = open(args.csv, 'w', encoding='utf-8', buffering=1)
        logf.write('t,' + ','.join(IDX.keys()) + '\n')

    def emit(msg):
        if not args.quiet:
            print(msg, flush=True)

    buf = b''
    t0 = time.monotonic()
    nframes = 0

    prev_ion = 0
    prev_ist = 0
    prev_arm = 0
    run = None
    done_count = 0
    all_runs = []

    try:
        while True:
            if args.seconds > 0 and (time.monotonic() - t0) > args.seconds:
                break

            chunk = ser.read(256)
            if not chunk:
                continue
            buf += chunk

            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                line = line.strip()
                if not line:
                    continue
                parts = line.decode('ascii', errors='replace').split(',')
                if len(parts) != NCOL:
                    continue
                try:
                    v = [int(p) for p in parts]
                except ValueError:
                    continue

                nframes += 1
                ts = time.monotonic() - t0

                if logf is not None:
                    logf.write('%.3f,%s\n' % (ts, ','.join(str(x) for x in v)))

                ion = v[IDX['ion']]
                ist = v[IDX['ist']]
                arm = v[IDX['arm']]
                yaw = deg(v[IDX['yaw']])
                dyaw = deg(v[IDX['dyaw']])
                side = v[IDX['side']]
                cruise = v[IDX['cruise']]
                err = v[IDX['err']]
                track_x = v[IDX['track_x']]
                turn = v[IDX['turn']]
                tgtL, tgtR = v[IDX['tgtL']], v[IDX['tgtR']]

                # ---- 视觉报入环 ----
                if prev_ion == 0 and ion == 1:
                    # 如果上一次还没收尾，说明车没真正开出去
                    if run is not None and run.t_done is not None:
                        run.reentry_t = ts
                        done_count += 1
                        all_runs.append(run)
                        print(run.report(done_count), flush=True)
                    run = IslandRun(ts, yaw, side)
                    emit('%.2fs  视觉入环      yaw=%.2f  side=%+d'
                         % (ts, yaw, side))
                elif prev_ion == 1 and ion == 0 and run is not None:
                    if run.t_start is not None and run.vision_lost is None:
                        run.vision_lost = ts
                        emit('%.2fs  [警告] 视觉放弃，状态机仍在 RUNNING' % ts)

                # ---- 状态机起点 ----
                if prev_ist == 0 and ist == 1 and run is not None:
                    run.t_start = ts
                    run.yaw_start = yaw
                    emit('%.2fs  状态机起点    yaw=%.2f  （延迟 %.0f 毫秒）'
                         % (ts, yaw, (ts - run.t_ion) * 1000.0))

                # ---- 武装 ----
                if prev_arm == 0 and arm == 1 and run is not None:
                    run.t_armed = ts
                    run.yaw_armed = yaw
                    emit('%.2fs  武装          yaw=%.2f' % (ts, yaw))

                # ---- 出岛判定 ----
                if prev_ist == 1 and ist == 2 and run is not None:
                    run.t_exit = ts
                    run.yaw_exit = yaw
                    run.dyaw_exit = dyaw
                    run.err_exit = err
                    run.trackx_exit = track_x
                    emit('%.2fs  出岛判定      dyaw=%+.2f  err=%d  track_x=%d'
                         % (ts, dyaw, err, track_x))

                # ---- 动作结束（交接瞬间）----
                if prev_ist == 2 and ist == 0 and run is not None:
                    run.t_done = ts
                    run.handoff = {
                        'err': err, 'track_x': track_x, 'turn': turn,
                        'yaw': yaw, 'dyaw': dyaw,
                    }
                    if run.t_exit is not None:
                        run.after_duration = ts - run.t_exit
                    emit('%.2fs  动作结束      err=%d  track_x=%d  turn=%d'
                         % (ts, err, track_x, turn))
                    if abs(err) > HANDOFF_ERR_WARN:
                        emit('       [警告] |err|=%d 过大，视觉接管即看到错误线' % abs(err))

                # ---- 统计 ----
                if run is not None and run.t_start is not None:
                    run.samples += 1
                    base = (tgtL + tgtR) / 2.0
                    scale = base / float(cruise) if cruise > 0 else 0.0

                    if ist == 1:            # RUNNING
                        if 0 < scale < run.scale_run_min:
                            run.scale_run_min = scale
                        if scale > run.scale_run_max:
                            run.scale_run_max = scale
                    if ist == 2:            # AFTER
                        if 0 < scale < run.scale_after_min:
                            run.scale_after_min = scale
                        if scale > run.scale_after_max:
                            run.scale_after_max = scale

                    # 交接后观察窗口
                    if run.t_done is not None and (ts - run.t_done) <= POST_WINDOW_S:
                        if run.post:
                            prev_yaw = run.post[-1][1]
                            run.post_deg += abs(wrap180(yaw - prev_yaw))
                        run.post.append((ts, yaw, err, track_x))
                        if abs(err) > abs(run.post_max_err):
                            run.post_max_err = float(err)
                        run.post_min_trackx = min(run.post_min_trackx, track_x)
                        run.post_max_trackx = max(run.post_max_trackx, track_x)

                    # 速度突增提示
                    if scale > args.spike_ratio and ist == 2:
                        emit('%.2fs  速度突增      %.2fx' % (ts, scale))

                prev_ion, prev_ist, prev_arm = ion, ist, arm

    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if logf is not None:
            logf.close()
        print()
        print('共 %d 帧，完成 %d 次环岛' % (nframes, done_count))
        if nframes > 0:
            print('平均帧率 %.1f fps' % (nframes / max(0.001, time.monotonic() - t0)))
        if run is not None:
            print('停止时还有一次环岛没跑完:')
            print(run.report(done_count + 1))
        if nframes == 0:
            print()
            print('一帧都没收到，检查：')
            print('  1. 串口号')
            print('  2. 固件里 VOFA_ENABLE 是不是 1')
            print('  3. 是不是被 VOFA+ 上位机占了串口')
    return 0


if __name__ == '__main__':
    sys.exit(main())
