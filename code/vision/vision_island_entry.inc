/* Detect a forward-opening gap with a single measured approach below it. */
enum {
    ENTRY_APEX_MIN_Y = 48,
    ENTRY_APEX_MAX_Y = 101,
    ENTRY_SUPPORT = 10,
    ENTRY_GAP_GROWTH = 7,
    ENTRY_CONFIRM = 2
};

static int s_wedge_hits;
static int s_wedge_side;
static int s_wedge_y;
static int s_wedge_x;

static int entry_run_center(int y, int i)
{
    return (g_runs[y][i].l + g_runs[y][i].r) / 2;
}

static int entry_is_narrow(int y, int i)
{
    int width = g_runs[y][i].r - g_runs[y][i].l + 1;
    return width >= CFG_RUN_W_MIN && width <= CFG_RUN_W_MAX_NARROW;
}

static int entry_find_wedge(int *side, int *apex_y, int *apex_x)
{
    int y, best = 0;

    for (y = ENTRY_APEX_MAX_Y; y >= ENTRY_APEX_MIN_Y; y--) {
        int near = g_mid_line[y + 4], bottom = g_mid_line[y + 14];
        int k, single = 0, split = 0;
        int start_gap = 0, last_gap = 0, left = 0, right = 0;
        int missed = 0, last_y = y;
        int direction;

        if (near < 0 || bottom < 0 || v_abs(near - bottom) > 12) { continue; }

        for (k = y + 4; k <= y + 14; k++) {
            int i, count = 0, aligned = 0;
            int ref = near + (bottom - near) * (k - y - 4) / 10;
            for (i = 0; i < g_run_num[k]; i++) {
                if (entry_is_narrow(k, i) && v_abs(entry_run_center(k, i) - ref) <= 40) {
                    count++;
                    if (v_abs(entry_run_center(k, i) - ref) <= 5) { aligned = 1; }
                }
            }
            if (count == 1 && aligned) { single++; }
        }
        if (single < 8) { continue; }

        for (k = y; k >= y - 24; k--) {
            int i, best_pair = -1, best_delta = 999;
            int projected = near + (near - bottom) * (y + 4 - k) / 10;

            for (i = 0; i + 1 < g_run_num[k]; i++) {
                int gap = g_runs[k][i + 1].l - g_runs[k][i].r - 1;
                int l = entry_run_center(k, i), r = entry_run_center(k, i + 1);
                int delta;
                if (!entry_is_narrow(k, i) || !entry_is_narrow(k, i + 1) ||
                    gap < 3 || gap > 42 || r - l > CFG_ISLE_SEP_MAX ||
                    (v_abs(projected - l) > 13 && v_abs(projected - r) > 13)) {
                    continue;
                }
                if (!split) {
                    if (gap > 14) { continue; }
                    delta = v_abs((l + r) / 2 - projected);
                } else {
                    if (v_abs(l - left) > 5 * (missed + 1) ||
                        v_abs(r - right) > 5 * (missed + 1)) { continue; }
                    delta = v_abs(l - left) + v_abs(r - right);
                }
                if (delta < best_delta) { best_pair = i; best_delta = delta; }
            }

            if (best_pair < 0) {
                if (++missed > (split ? 2 : 5)) { break; }
                continue;
            }
            missed = 0;
            last_gap = g_runs[k][best_pair + 1].l - g_runs[k][best_pair].r - 1;
            left = entry_run_center(k, best_pair);
            right = entry_run_center(k, best_pair + 1);
            if (!split) { start_gap = last_gap; }
            split++;
            last_y = k;
        }

        if (split < ENTRY_SUPPORT || split <= best || last_gap - start_gap < ENTRY_GAP_GROWTH) {
            continue;
        }

        /* The branch away from the local approach tangent is the entry side. */
        {
            int projected = near + (near - bottom) * (y + 4 - last_y) / 10;
            int dl = projected - left;
            int dr = right - projected;
            if (v_abs(dr - dl) < 5) { continue; }
            direction = dr > dl ? 1 : -1;
        }
        best = split;
        *side = direction;
        *apex_y = y;
        *apex_x = near;
    }
    return best;
}

static int entry_wedge_confirm(void)
{
    int side, y, x;

    if (g_cross_rows > 0 || g_corner_dir != 0 || g_path_rows < 24 ||
        !entry_find_wedge(&side, &y, &x)) {
        s_wedge_hits = 0;
        return 0;
    }
    if (side != s_wedge_side || v_abs(y - s_wedge_y) > 23 ||
        v_abs(x - s_wedge_x) > 18) {
        s_wedge_hits = 0;
    }
    s_wedge_side = side;
    s_wedge_y = y;
    s_wedge_x = x;
    if (++s_wedge_hits < ENTRY_CONFIRM) { return 0; }
    s_wedge_hits = 0;
    return side;
}
