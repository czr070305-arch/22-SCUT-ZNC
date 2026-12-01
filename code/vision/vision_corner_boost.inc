#ifndef CFG_CORNER_PHASE_ENABLE
#define CFG_CORNER_PHASE_ENABLE (1)
#endif
#ifndef CFG_CORNER_PATH_ENABLE
#define CFG_CORNER_PATH_ENABLE (0)   /* 2026-11-30: 关闭直角路径状态机, 直角完全交给巡线 PID */
#endif
/*
 * 普通循迹的近端急弯增强；仅在 elem_update() 完成后调用。
 * 重要：不写 g_runs、g_mid_line、g_edge_*、g_corner_dir 或任何元素状态。
 * 环岛/出岛/十字锁定/分叉候选优先，存在歧义就保留原输出。
 * 本模块不依赖旧直角确认计数，不固定方向，不外推不存在的白线。
 */
#include <math.h>

/* 独立总开关：置 0 可恢复旧的普通循迹输出；环岛参数不在这里。 */
#ifndef CFG_CORNER_BOOST_ENABLE
#define CFG_CORNER_BOOST_ENABLE       (0)   /* 2026-11-30: 关闭直角增强, 回到普通巡线输出 */
#endif
#define CFG_BOOST_CORNER_MIN_Y        (55)    /* 只接近端，越大越晚介入 */
#define CFG_BOOST_CORNER_MIN_SIDE     (16)    /* 横向至少连续测得的列数 */
#define CFG_BOOST_CORNER_MAX_SIDE     (48)    /* 不跨越很远的赛道寻找目标 */
#define CFG_BOOST_CORNER_COLUMN_TOL   (8)     /* 横向接线时，纵向搜索半窗 */
#define CFG_BOOST_CORNER_COLUMN_WMAX  (20)    /* 竖扫白段宽度上限 */
#define CFG_BOOST_CORNER_SIDE_LOOK    (40.0f) /* 转角后沿实测白线前瞻的像素 */
#define CFG_BOOST_CORNER_APPROACH_PAD (8.0f)  /* 最多提前 LOOK+8 像素介入 */
#define CFG_BOOST_CORNER_GAIN         (1.20f) /* 只放大实测急弯目标的偏差 */
#define BOOST_PATH_CAP                (V_H + CFG_BOOST_CORNER_MAX_SIDE + 4)

/* 可在调试器观察：dir=-1左/0未介入/+1右；points=横向实测支持列数。
 * 这是普通循迹辅助信息，不是 g_state 元素状态，不会阻挡下一弯。 */
int g_corner_boost_dir = 0;
int g_corner_boost_points = 0;
static uint8 s_boost_x[BOOST_PATH_CAP];
static uint8 s_boost_y[BOOST_PATH_CAP];
static int s_boost_count = 0;

/* 查询的是二值化去噪后真实白段，避免显示图和处理图阈值差异。 */
static int boost_white(int x, int y)
{
    int i;
    if (x < 0 || x >= V_W || y < 0 || y >= V_H) return 0;
    for (i = 0; i < g_run_num[y]; ++i) {
        if (x >= g_runs[y][i].l && x <= g_runs[y][i].r) return 1;
    }
    return 0;
}

static int boost_segment_white(int x0, int y0, int x1, int y1)
{
    int dx = x1-x0, dy = y1-y0;
    int n = iabs(dx) > iabs(dy) ? iabs(dx) : iabs(dy);
    int k;
    if (!n) return boost_white(x0, y0);
    for (k = 0; k <= n; ++k) {
        int x = x0 + (int)((float)dx*k/n + (dx >= 0 ? 0.5f : -0.5f));
        int y = y0 + (int)((float)dy*k/n + (dy >= 0 ? 0.5f : -0.5f));
        if (!boost_white(x, y)) return 0;
    }
    return 1;
}

static void boost_append(int x, int y)
{
    if (s_boost_count < BOOST_PATH_CAP) {
        s_boost_x[s_boost_count] = (uint8)x;
        s_boost_y[s_boost_count] = (uint8)y;
        ++s_boost_count;
    }
}

/* 在相邻一列里找纵向白段中心。前4列放宽窗口以跨过拐角，
 * 之后收窄；碰到窗口截断、过厚白区或断线即结束，不跳过黑区。 */
static int boost_column(int x, int seed_y, int tol, int *result_y)
{
    int low = seed_y-tol, high = seed_y+tol;
    int y, best = -1, best_d = V_H;
    if (low < 0) low = 0;
    if (high >= V_H) high = V_H-1;
    y = low;
    while (y <= high) {
        int first, last, center, d;
        if (!boost_white(x, y)) { ++y; continue; }
        first = y;
        while (y <= high && boost_white(x, y)) ++y;
        last = y-1;
        if (first == low || last == high || last-first+1 < 2 ||
            last-first+1 > CFG_BOOST_CORNER_COLUMN_WMAX) continue;
        center = (first+last)/2;
        d = iabs(center-seed_y);
        if (d < best_d) { best = center; best_d = d; }
    }
    if (best < 0) return 0;
    *result_y = best;
    return 1;
}

/* 探测横向连续路径。只有左右恰好一侧有效才接入，双侧有效让给
 * 十字逻辑。commit=0只探测；commit=1再把同一条实测线加入有序路径。 */
static int boost_side_trace(int cx, int cy, int left, int right,
                             int seed_y, int side, int commit)
{
    int x = side > 0 ? right+2 : left-2;
    int px = cx, py = cy, first_y = 0, count = 0, k;
    for (k = 0; k < CFG_BOOST_CORNER_MAX_SIDE; ++k, x += side) {
        int yy, tol = CFG_BOOST_CORNER_COLUMN_TOL;
        if (x < 2 || x >= V_W-2) break;
        if (k < 4) tol *= 3;
        if (!boost_column(x, k ? py : seed_y, tol, &yy)) break;
        if (k && iabs(yy-py) > 3) break;
        if (!boost_segment_white(px, py, x, yy)) break;
        if (!count) first_y = yy;
        if (commit) boost_append(x, yy);
        px = x; py = yy; ++count;
    }
    /* 这里只补近水平的急转弯，普通斜线/缓弯继续走原循迹。 */
    if (count < CFG_BOOST_CORNER_MIN_SIDE ||
        iabs(py-first_y)*100 > (count-1)*65) return 0;
    return count;
}

/* 检查的是当前白线是否连续向前穿过横线，不能把隔着黑区的远线
 * 当成前方延续。连续前向通道存在时不擅自改成侧向转弯。 */
static int boost_forward_connected(int x, int y)
{
    int k, dx;
    for (k = 0; k <= CFG_BOOST_CORNER_COLUMN_WMAX; ++k) {
        int found = 0;
        if (y-k < 0) return 1;
        for (dx = -2; dx <= 2; ++dx) {
            if (boost_white(x+dx, y-k)) { found = 1; break; }
        }
        if (!found) return 0;
    }
    return 1;
}

/* 根据真实相邻点累计图像弧长，不把“向上几行”等同于拐弯后走多远。
 * 保留原 LOOK 的像素尺度；像素弧长不是经过标定的地面距离。 */
static float boost_path_length(int end)
{
    int i;
    float total = 0.0f;
    for (i = 1; i < end; ++i) {
        float dx = (float)s_boost_x[i]-s_boost_x[i-1];
        float dy = (float)s_boost_y[i]-s_boost_y[i-1];
        total += sqrtf(dx*dx+dy*dy);
    }
    return total;
}

static int boost_try_entry(int boost_before)
{
    int y0, y, x, left, right, width, n, i, side = 0, support = 0;
    int look_x = -1, look_y = -1;
    float approach = 0.0f, desired, measured, original, magnitude, original_mag;
    int sample_x, sample_y;
    g_corner_boost_dir = 0;
    g_corner_boost_points = 0;
    s_boost_count = 0;
    if (!CFG_CORNER_BOOST_ENABLE || !boost_before) return 0;
    if (!elem_corner_boost_allowed()) return 0;
    if (g_island_on || g_exit_active || g_elem != 0 || g_prefer_side != 0 ||
        g_cross_rows > 0 || g_isle_rows > 0 || g_fork_rows > 0) return 0;
#if CFG_CROSS_LOCK
    if (s_cross_lock_cnt > 0) return 0;
#endif
    if (g_path_rows < (CFG_CORNER_PATH_ENABLE ? 3 : CFG_MIN_ROWS_STEER) || g_bottom_x < 0) return 0;

    /* 从原来已经确认的近端起点开始，但不复用可能被旧直角补点改变的
     * 远端中线。以下只读二值白段，另建控制专用的有序点列。 */
    for (y0 = V_H-1; y0 >= 0 && g_mid_line[y0] < 0; --y0) { }
    if (y0 < CFG_BOOST_CORNER_MIN_Y) return 0;
    x = g_bottom_x; left = right = -1;
    for (i = 0; i < g_run_num[y0]; ++i) {
        if (x >= g_runs[y0][i].l && x <= g_runs[y0][i].r) {
            left = g_runs[y0][i].l; right = g_runs[y0][i].r; break;
        }
    }
    if (left < 0 || right-left+1 > CFG_RUN_W_MAX_NARROW) return 0;
    x = (left+right)/2; width = right-left+1;
    boost_append(x, y0);
    for (y = y0-1; y >= CFG_BOOST_CORNER_MIN_Y; --y) {
        int idx = -1, best_d = V_W;
        for (i = 0; i < g_run_num[y]; ++i) {
            int l = g_runs[y][i].l, r = g_runs[y][i].r;
            int c = (l+r)/2, d = iabs(c-x);
            if (x < l-CFG_RUN_EDGE_TOL || x > r+CFG_RUN_EDGE_TOL) continue;
            if (d < best_d) { idx = i; best_d = d; }
        }
        if (idx < 0) return 0; /* 黑区之后的远线不重接 */
        {
            int l = g_runs[y][idx].l, r = g_runs[y][idx].r;
            int w = r-l+1, c = (l+r)/2;
            if (w > CFG_RUN_W_MAX_NARROW || w >= width*3) {
                int a, b;
                if (s_boost_count < (CFG_CORNER_PATH_ENABLE ? 3 : CFG_MIN_ROWS_STEER) ||
                    boost_forward_connected(x, y)) return 0;
                a = boost_side_trace(x, y+1, left, right, y, -1, 0);
                b = boost_side_trace(x, y+1, left, right, y, 1, 0);
                if ((a > 0) == (b > 0)) return 0; /* 没有侧路或双侧路：不猜 */
                side = a ? -1 : 1; support = a ? a : b;
                approach = boost_path_length(s_boost_count);
                if (approach > tune_get(TUNE_LOOKAHEAD)+CFG_BOOST_CORNER_APPROACH_PAD)
                    return 0;
                boost_side_trace(x, y+1, left, right, y, side, 1);
                break;
            }
            if (w < CFG_RUN_W_MIN || iabs(c-x) > CFG_ROW_STEP_MAX ||
                !boost_segment_white(x, y+1, c, y)) return 0;
            x = c; left = l; right = r; width = w;
            boost_append(x, y);
        }
    }
    if (!side) return 0;


    /* 目标取自转角后实际测到的横线，最多横向40像素。
     * 不再把横向18像素的近目标拿来覆盖原本更大的弯道误差。 */
    sample_x = x; sample_y = y+1;
    n = s_boost_count;
    for (i = 0; i < n; ++i) {
        int lateral = ((int)s_boost_x[i]-x)*side;
        if (lateral <= 0) continue;
        sample_x = s_boost_x[i]; sample_y = s_boost_y[i];
        if ((float)lateral >= CFG_BOOST_CORNER_SIDE_LOOK) break;
    }
    look_x = sample_x; look_y = sample_y;
    measured = (float)(look_x-V_W/2)*CFG_ERR_OFF_W;
    /* 实测目标必须明确位于所选转弯方向；目标仍含糊时保留原输出。 */
    if (measured*(float)side < 18.0f) return 0;
    original = g_steer_err;
    original_mag = original < 0.0f ? -original : original;
    magnitude = (measured < 0.0f ? -measured : measured)*CFG_BOOST_CORNER_GAIN;
    /* 同方向原有请求是下限。每帧都基于原控制链重新计算，绝不
     * 递归累加放大，也不再增加低通或14像素/帧的转向延迟。 */
    if (original*(float)side > 0.0f &&
        original_mag*CFG_BOOST_CORNER_GAIN > magnitude)
        magnitude = original_mag*CFG_BOOST_CORNER_GAIN;
    if (magnitude > 90.0f) magnitude = 90.0f;
    if (original*(float)side > 0.0f && original_mag > magnitude)
        return 0; /* 原版已给出更大的同向请求，完全保留它。 */
    desired = (float)side*magnitude;
    if (desired-original < 0.001f && desired-original > -0.001f) return 0;
    g_steer_err = desired;
    g_look_x = look_x; g_look_y = look_y;
    g_corner_boost_dir = side;
    g_corner_boost_points = support;
    return 1;
}

#include "vision_corner_path.inc"
