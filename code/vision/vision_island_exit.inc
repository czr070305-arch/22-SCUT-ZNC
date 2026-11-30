/* Included by vision_track.c. The raw path remains available to elem_update. */
enum {
    EXIT_SCAN_STEP = 3,
    EXIT_SAMPLE_NEAR = 10,
    EXIT_SAMPLE_FAR = 28,
    EXIT_MIN_SUPPORT = 8,
    EXIT_MAX_RESIDUAL = 4,
    EXIT_CONFIRM = 2,
    EXIT_HANDOFF = 3,
    EXIT_HOLD_FRAMES = 6,
    EXIT_MAX_BRIDGE = 9
};

typedef struct {
    float slope;
    float x0;
    int junction_y;
} exit_line_t;

static exit_line_t s_exit_line;
static int s_exit_hits;
static int s_exit_misses;
static int s_exit_near;
static int s_exit_ready;
static int s_exit_rows;
static short s_exit_mid[V_H];
static float s_exit_command;
static int s_exit_command_x, s_exit_command_y;
static int s_exit_command_ok;
static int s_exit_heading_ok;

/* Public diagnostics distinguish the phase gate from missing geometry. */
int g_island_exit_state;
int g_island_exit_reason;
int g_island_exit_support;

static float exit_abs(float x)
{
    return x < 0.0f ? -x : x;
}

static float exit_x_at(const exit_line_t *line, int y)
{
    return line->x0 + line->slope * (float)y;
}

static int exit_run_center(int y, int i)
{
    return (g_runs[y][i].l + g_runs[y][i].r) / 2;
}

static int exit_sample(int y, float x)
{
    int i;
    int best = -1;
    float error = EXIT_MAX_RESIDUAL + 0.01f;

    for (i = 0; i < g_run_num[y]; ++i) {
        int width = g_runs[y][i].r - g_runs[y][i].l + 1;
        int center = exit_run_center(y, i);
        float delta = exit_abs((float)center - x);
        if (width >= CFG_RUN_W_MIN && width <= CFG_RUN_W_MAX_NARROW && delta < error) {
            best = center;
            error = delta;
        }
    }
    return best;
}

static int exit_fit_band(const exit_line_t *seed, int first, int last,
                         exit_line_t *fit)
{
    int y;
    int count = 0, min_y = last, max_y = first;
    int sx = 0, sy = 0, syy = 0, sxy = 0;
    int denom;

    for (y = first; y <= last; ++y) {
        int x = exit_sample(y, exit_x_at(seed, y));
        if (x >= 0) {
            if (count == 0) { min_y = y; }
            max_y = y;
            count++;
            sx += x;
            sy += y;
            syy += y * y;
            sxy += y * x;
        }
    }
    if (count < EXIT_MIN_SUPPORT || max_y - min_y < EXIT_MIN_SUPPORT - 1) {
        return 0;
    }
    denom = count * syy - sy * sy;
    if (denom <= 0) { return 0; }
    fit->slope = (float)(count * sxy - sx * sy) / (float)denom;
    fit->x0 = ((float)sx - fit->slope * (float)sy) / (float)count;
    fit->junction_y = seed->junction_y;
    return count;
}

/* Verify a second measured branch converging on the candidate main line.
 * Its separation is the dark wedge. The old raw midline is only a tie-breaker.
 */
static int exit_approach_support(const exit_line_t *main_line, int junction_y)
{
    int y, count = 0, previous = -1, misses = 0;
    int first_gap = 0, last_gap = 0, side = 0;
    int sx = 0, sy = 0, syy = 0, sxy = 0;
    int denom;
    float slope, x0;

    for (y = junction_y + EXIT_SAMPLE_FAR; y >= junction_y + 7; --y) {
        int i, best = -1, best_cost = 10000;
        int main_run = -1;
        float main_x = exit_x_at(main_line, y);
        for (i = 0; i < g_run_num[y]; ++i) {
            int width = g_runs[y][i].r - g_runs[y][i].l + 1;
            if (width >= CFG_RUN_W_MIN && width <= CFG_RUN_W_MAX_NARROW &&
                exit_abs((float)exit_run_center(y, i) - main_x) <= EXIT_MAX_RESIDUAL) {
                main_run = i;
                break;
            }
        }
        for (i = 0; i < g_run_num[y]; ++i) {
            int width = g_runs[y][i].r - g_runs[y][i].l + 1;
            int x = exit_run_center(y, i);
            int distance = x - (int)main_x;
            int cost, gap;
            if (main_run < 0 || i == main_run) { continue; }
            gap = distance > 0 ? g_runs[y][i].l - g_runs[y][main_run].r - 1 :
                                 g_runs[y][main_run].l - g_runs[y][i].r - 1;
            if (width < CFG_RUN_W_MIN || width > CFG_RUN_W_MAX_NARROW ||
                gap < 3 || gap > 65 ||
                iabs(distance) < 8 || iabs(distance) > 75 ||
                (side && distance * side <= 0)) { continue; }
            if (previous >= 0) {
                cost = iabs(x - previous);
                if (cost > 6 * (misses + 1)) { continue; }
            } else {
                cost = g_mid_line[y] >= 0 ? iabs(x - g_mid_line[y]) : iabs(distance);
            }
            if (cost < best_cost) { best = i; best_cost = cost; }
        }
        if (best < 0) {
            if (count && ++misses > 3) { break; }
            continue;
        }
        previous = exit_run_center(y, best);
        if (!count) {
            side = previous > main_x ? 1 : -1;
        }
        last_gap = side > 0 ? g_runs[y][best].l - g_runs[y][main_run].r - 1 :
                              g_runs[y][main_run].l - g_runs[y][best].r - 1;
        if (!count) { first_gap = last_gap; }
        misses = 0;
        count++;
        sx += previous; sy += y; syy += y * y; sxy += y * previous;
    }
    denom = count * syy - sy * sy;
    if (count < EXIT_MIN_SUPPORT || first_gap - last_gap < 4 || denom <= 0) {
        return 0;
    }
    slope = (float)(count * sxy - sx * sy) / (float)denom;
    x0 = ((float)sx - slope * (float)sy) / (float)count;
    if (exit_abs(x0 + slope * junction_y - exit_x_at(main_line, junction_y)) > 12.0f) {
        return 0;
    }
    return count;
}

static int exit_find_junction(exit_line_t *best)
{
    int y;
    int best_score = 0;

    for (y = V_H - 1 - EXIT_SAMPLE_FAR; y >= EXIT_SAMPLE_FAR + 4; y -= EXIT_SCAN_STEP) {
        int near_y = y + EXIT_SAMPLE_NEAR;
        int far_y = y + EXIT_SAMPLE_FAR;
        int a, b;

        if (g_run_num[near_y] == 0 ||
            g_run_num[far_y] < 2) {
            continue;
        }
        for (a = 0; a < g_run_num[near_y]; ++a) {
            int x1 = exit_run_center(near_y, a);
            for (b = 0; b < g_run_num[far_y]; ++b) {
                exit_line_t seed, lower, upper;
                int x2 = exit_run_center(far_y, b);
                int n_lower, n_upper, n_approach, score;
                float join;

                seed.slope = (float)(x2 - x1) / (float)(far_y - near_y);
                seed.x0 = (float)x1 - seed.slope * (float)near_y;
                seed.junction_y = y;
                if (exit_abs(seed.slope) > 2.25f) {
                    continue;
                }
                n_lower = exit_fit_band(&seed, near_y, far_y, &lower);
                if (!n_lower) { continue; }
                join = exit_x_at(&lower, y);
                n_upper = exit_fit_band(&lower, y - EXIT_SAMPLE_FAR,
                                        y - EXIT_SAMPLE_NEAR, &upper);
                if (!n_upper || exit_abs(lower.slope - upper.slope) > 0.35f ||
                    exit_abs(join - exit_x_at(&upper, y)) > 6.0f) {
                    continue;
                }
                n_approach = exit_approach_support(&upper, y);
                if (!n_approach) { continue; }
                score = n_lower + n_upper + n_approach;
                if (score > best_score) {
                    *best = upper;
                    best_score = score;
                }
            }
        }
    }
    g_island_exit_support = best_score;
    return best_score > 0;
}

static int exit_same_line(const exit_line_t *a, const exit_line_t *b)
{
    return exit_abs(exit_x_at(a, 44) - exit_x_at(b, 44)) <= 16.0f &&
           exit_abs(a->slope - b->slope) <= 0.6f;
}

static int exit_same_near_line(const exit_line_t *a, const exit_line_t *b)
{
    return exit_abs(exit_x_at(a, V_H - 5) - exit_x_at(b, V_H - 5)) <= 14.0f &&
           exit_abs(a->slope - b->slope) <= 0.55f;
}

/* Refresh the selected exit from real white runs as the junction passes. */
static int exit_refresh(exit_line_t *best)
{
    int band, a, b, best_score = 0;
    static const int anchors[][2] = {{25, 42}, {48, 67}, {80, 100}};

    for (band = 0; band < 3; ++band) {
        int y1 = anchors[band][0];
        int y2 = anchors[band][1];
    for (a = 0; a < g_run_num[y1]; ++a) {
        int x1 = exit_run_center(y1, a);
        for (b = 0; b < g_run_num[y2]; ++b) {
            exit_line_t seed, fit;
            int x2 = exit_run_center(y2, b);
            int score, near_support = 0, y;

            seed.slope = (float)(x2 - x1) / (float)(y2 - y1);
            seed.x0 = (float)x1 - seed.slope * (float)y1;
            seed.junction_y = -1;
            if (!exit_same_line(&s_exit_line, &seed) &&
                !(s_exit_near > 0 && exit_same_near_line(&s_exit_line, &seed))) {
                continue;
            }
            score = exit_fit_band(&seed, y1 - 7, y2 + 4, &fit);
            if (score < 15) { continue; }
            for (y = V_H - 17; y < V_H; ++y) {
                if (exit_sample(y, exit_x_at(&fit, y)) >= 0) { near_support++; }
            }
            if (exit_same_line(&s_exit_line, &fit) ||
                (s_exit_near > 0 && near_support >= EXIT_MIN_SUPPORT &&
                 exit_same_near_line(&s_exit_line, &fit))) {
                score += near_support;
                score -= (int)exit_abs(exit_x_at(&s_exit_line, 44) -
                                       exit_x_at(&fit, 44));
                if (score > best_score) {
                    *best = fit;
                    best_score = score;
                }
            }
    }
    }
    }
    g_island_exit_support = best_score;
    return best_score > 0;
}

static void exit_build_path(const exit_line_t *line)
{
    int y;
    int near_hits = 0, aligned_hits = 0, near_last = -1;
    int near_x = -1, near_first = -1, gap = 0, last = -1;
    int near_min = V_H - 36;

    s_exit_rows = 0;
    for (y = 0; y < V_H; ++y) { s_exit_mid[y] = -1; }
    /* From far to near, bridge only short gaps around the junction. */
    for (y = CFG_TRACK_TOP; y < V_H; ++y) {
        float expected = exit_x_at(line, y);
        int x;
        if (line->junction_y >= 0 && y > line->junction_y + 5) {
            s_exit_mid[y] = (short)g_mid_line[y];
            continue;
        }
        x = exit_sample(y, expected);
        if (x >= 0) {
            if (last >= 0 && gap <= EXIT_MAX_BRIDGE) {
                int k;
                for (k = last + 1; k < y; ++k) {
                    s_exit_mid[k] = (short)exit_x_at(line, k);
                }
            }
            gap = 0;
            last = y;
            s_exit_mid[y] = (short)x;
            s_exit_rows++;
        } else {
            gap++;
        }
    }
    if (line->junction_y >= 0 && last >= line->junction_y - EXIT_MAX_BRIDGE) {
        int target_y = line->junction_y + 6;
        int raw = g_mid_line[target_y];
        if (raw >= 0 && exit_abs((float)raw - exit_x_at(line, line->junction_y)) <= 14.0f) {
            for (y = last + 1; y < target_y; ++y) {
                s_exit_mid[y] = (short)((s_exit_mid[last] * (target_y - y) +
                                        raw * (y - last)) / (target_y - last));
            }
        }
    }
    /* Handoff needs agreement with the measured near path, not the last image row.
     * Count the main line independently of the short junction bridge above.
     */
    for (y = near_min; y < V_H; ++y) {
        int x = exit_sample(y, exit_x_at(line, y));
        if (x < 0) { continue; }
        if (!near_hits) { near_first = y; }
        near_hits++;
        near_last = y;
        near_x = x;
        if (g_mid_line[y] >= 0 && iabs(g_mid_line[y] - x) <= 7) { aligned_hits++; }
    }
    /* A crossing point alone does not establish that the vehicle is aligned. */
    s_exit_heading_ok = exit_abs(line->slope) <= CFG_EXIT_HANDOFF_SLOPE_MAX &&
        exit_abs(exit_x_at(line, V_H - 15) - (float)(V_W / 2)) <= CFG_EXIT_HANDOFF_CENTER_MAX;
    s_exit_near = (s_exit_heading_ok &&
                   near_hits >= CFG_EXIT_HANDOFF_MIN_ROWS && aligned_hits >= EXIT_MIN_SUPPORT &&
                   near_last - near_first >= CFG_EXIT_HANDOFF_MIN_SPAN &&
                   near_last >= V_H - 21 && g_bottom_x >= 0 &&
                   iabs(near_x - g_bottom_x) <= 14) ?
                  s_exit_near + 1 : 0;
    if (s_exit_near >= EXIT_HANDOFF) {
        /* Only a measured near-end center may replace the next seed. */
        s_prev_bottom = near_x;
#if (CFG_CROSS_LOCK)
        s_last_clean_x = s_prev_bottom;
#endif
        s_exit_ready = 1;
    }
}

void track_island_exit_observe(int allow_takeover)
{
    exit_line_t line;
    int found;

    s_exit_rows = 0;
    if (g_exit_active) {
        found = exit_refresh(&line);
        if (!found) {
            found = exit_find_junction(&line);
            if (found && !exit_same_line(&s_exit_line, &line)) { found = 0; }
        }
        if (!found) {
            s_exit_near = 0;
            g_island_exit_support = 0;
            if (s_exit_misses < 1000) { s_exit_misses++; }
            g_island_exit_state = s_exit_misses <= EXIT_HOLD_FRAMES ? VISION_EXIT_HOLD : VISION_EXIT_LOST;
            g_island_exit_reason = 4;
            return;
        }
    } else {
        found = exit_find_junction(&line);
        if (!allow_takeover) {
            s_exit_hits = 0;
            g_island_exit_state = VISION_EXIT_GUARD;
            g_island_exit_reason = 1;
            return;
        }
        if (!found) {
            s_exit_hits = 0;
            g_island_exit_state = VISION_EXIT_SEARCH;
            g_island_exit_reason = 2;
            return;
        }
        if (!s_exit_hits || !exit_same_line(&s_exit_line, &line)) { s_exit_hits = 0; }
        s_exit_hits++;
        g_island_exit_state = VISION_EXIT_CANDIDATE;
        g_island_exit_reason = 3;
    }
    s_exit_line = line;
    s_exit_misses = 0;
    if (s_exit_hits >= EXIT_CONFIRM) {
        g_exit_active = 1;
        exit_build_path(&line);
        g_island_exit_state = s_exit_ready ? VISION_EXIT_READY : VISION_EXIT_TRACK;
        g_island_exit_reason = s_exit_ready ? 0 : (s_exit_heading_ok ? 5 : 6);
    }
}

void track_island_exit_update(int search)
{
    if (search) {
        track_island_exit_observe(1);
        return;
    }
    g_exit_active = 0;
    s_exit_hits = s_exit_misses = s_exit_near = s_exit_ready = s_exit_rows = 0;
    s_exit_command_ok = 0;
    s_exit_heading_ok = 0;
    g_island_exit_state = VISION_EXIT_OFF;
    g_island_exit_reason = g_island_exit_support = 0;
}

const char *track_island_exit_status(void)
{
    static const char *labels[] = {"I", "I", "S", "J", "E", "H", "D", "F"};
    if (g_island_exit_state < VISION_EXIT_OFF || g_island_exit_state > VISION_EXIT_LOST) { return "F"; }
    return labels[g_island_exit_state];
}

int track_island_exit_ready(void)
{
    return s_exit_ready;
}
