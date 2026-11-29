#include "island.h"
#include "ctrl.h"              /* CTRL_PERIOD_MS */
#include "hardware/hw_imu.h"
#include <math.h>

/* ============================================================================
 * island.c --- 环岛状态机实现
 *
 * 全部状态都是 static：程序生命周期内只有一辆车、一个环岛，不需要实例化。
 * 状态由 ctrl_tick() 在 TIM7 中断里推进（4ms 一次），
 * 入口 island_set_vision_on() 由主循环 task_track 每帧喂（约 20ms 一次）。
 * 两者频率不同但都是"最新值"语义，用 volatile 就行，不需要队列。
 * ==========================================================================*/

//==================== 内部状态 ====================

static volatile island_state_enum s_st = ISLAND_ST_IDLE;

/* 入环瞬间记录的车头朝向（度）。所有判据都是相对它的差值。 */
static float s_start_yaw = 0.0f;

/* 视觉这一帧报的"在不在环岛里" */
static volatile uint8 s_vision_on = 0;

/* 环岛左右方向，只做遥测 */
static volatile int s_side = 0;

/* 2026-11-29: 进环那一刻锁存的方向，只给"出岛门限选哪个值"用。
 * 为什么不用 s_side: 它每帧被 island_set_side() 刷新，出岛判定那一刻
 * 视觉可能已经清掉 g_island_on（elem_side 归 0），方向就丢了。
 *   +1 = 右环岛 / -1 = 左环岛 / 0 = 未知 */
static int s_latched_side = 0;

/* 一级判据是否已通过（转过 > ISLAND_ENTER_DEG）。
 *
 * 这是整套逻辑的核心防护：没有它，刚进环 Δyaw ≈ 0 会立刻满足 < 25 而出岛。
 * 一旦置 1 就保持到本次环岛结束。 */
static uint8 s_exit_armed = 0;

/* 计时器，单位 ms，由 island_tick 按 CTRL_PERIOD_MS 累加 */
static uint32 s_running_ms = 0;
static uint32 s_after_ms   = 0;     /* AFTER 阶段已过的时间 */

/* AFTER 阶段：本周期给 ctrl 的 yaw 转向量（RPM 量纲，和视觉 turn 一致） */
static volatile float s_after_turn = 0.0f;

/* AFTER 阶段的积分累加器（单位：度·秒）
 *
 * 每周期 += delta * dt，乘以 ISLAND_AFTER_KI 得到 RPM。
 * 作用：消除纯 P 的稳态误差 —— delta 很小时 P 项推不动车，
 *      但积分会持续累加直到推得动。
 *
 * 每次进入 AFTER 时清零，避免上一次的残留影响这一次。 */
static float s_after_integral = 0.0f;

/* 待处理"请视觉退出"请求 */
static volatile uint8 s_exit_req = 0;

/* ---- 强制出口标记（2026-11-28 新增）----
 *
 * 超时后不再直接进 AFTER，只是把这个标记置 1，
 * 车继续在环内巡线，等 |delta| 下一次回到出口窗口时才真正出岛。
 *
 * 为什么必须这样：
 *   超时的那一刻 delta 可能是任意值（实测 98 度），
 *   AFTER 用 turn = KP * delta 直接打满舵，
 *   车在环岛内部某个随机位置被甩出去。
 *   而 delta 是 360 度周期的量，出口窗口每绕一圈都会再出现一次，
 *   等下一次窗口出去，出岛点就永远在环岛出口的物理位置上。 */
static uint8 s_force_exit = 0;

/* ---- 卡死检测（2026-11-28 新增）----
 *
 * s_force_exit 置位后靠"等下一个出口窗口"出岛。
 * 但如果车根本没在绕圈（撞墙、打滑、卡在岛壁），
 * delta 不再变化就永远等不到窗口。
 *
 * 这两个变量每秒比较一次 s_lap_deg 的增量：
 * 增量太小 = 卡死，直接放弃本次环岛。
 *
 * 为什么用 s_lap_deg 而不是 yaw：
 *   s_lap_deg 只增不减，不受 wrap180 折返影响。 */
static uint32 s_stall_ms      = 0;
static float  s_stall_lap_deg = 0.0f;

/* 最近一次算出的相对角度，遥测用 */
static volatile float s_delta_yaw = 0.0f;

/* ---- 累计转角（2026-11-28 新增）----
 *
 * 每周期累加 |Δyaw|，只增不减。用来区分"真的绕了一圈"和
 * "只是车头恰好转回了入环朝向"。
 *
 * 为什么需要它：
 *   原来只看 |delta| < EXIT_DEG。车在环里绕圈时，每一圈都会
 *   经过"车头 ≈ 入环朝向"这个状态，于是反复触发出岛加。
 *   加上"累计转满一圈"这个条件后，误触发被彻底排除。
 *
 * s_last_delta 是上一周期的 delta，用来算本周期实际转了多小。 */
static float  s_lap_deg    = 0.0f;
static float  s_last_delta = 0.0f;

/* ---- 交接保护（2026-11-28 新增）----
 *
 * s_vis_valid / s_vis_x 是视觉每帧喂进来的"质量探针"，
 * 用来在 AFTER 结束前判断"现在交回视觉安全吗"。
 *
 * s_handoff_ms 是渐变交接的计时。
 *
 * 为什么需要：
 *   实测两次失败都发生在交接这一刻：
 *     左环岛 track_x = -1（丢线）→ 交回后 3 秒刹停
 *     右环岛 track_x = 165（内环）→ 一帧满舵拽回环里
 *   固定时长不知道视觉当时看到什么，硬切换又在 4ms 内换完控制源。 */
static volatile uint8 s_vis_valid = 0;
static volatile int   s_vis_x     = -1;
static uint32 s_handoff_ms = 0;

/* ---- AFTER 收敛计时（2026-11-28 新增）----
 *
 * AFTER 不再按固定时长交回，改成"车头真正回到入环朝向"才交：
 * |delta| 连续 ISLAND_AFTER_SETTLE_MS 小于 ISLAND_AFTER_SETTLE_DEG。
 * 这个变量就是那个"连续小误差"的计时器，|delta| 一大就清零。 */
static uint32 s_settle_ms = 0;

/* AFTER 上一周期的 delta，用来算微分项（见 ISLAND_AFTER_KD）。
 * 每次进 AFTER 时清零，避免跨次残留造成一次 D 冲击。 */
static float s_after_last_delta = 0.0f;

/* ---- 角度环测试台（2026-11-28 新增）----
 *
 * 见 island.h 的接口说明。这里只是把同一份角度环代码
 * 用另一组参数跑起来，所以变量与 AFTER 那套刻意分开，
 * 调测试参数不会污染实车出岛参数。
 *
 * 全部由 island_tick() 在 TIM7 4ms 中断里推进，
 * 与出岛时的执行环境完全一致。 */
static volatile uint8  s_test_enter_req    = 0;
static volatile uint8  s_test_exit_req     = 0;
static volatile float  s_test_enter_target = 0.0f;

static volatile float  s_test_kp     = 30.0f;   /* 与 ISLAND_AFTER_KP 同量纲 */
static volatile float  s_test_ki     = 0.0f;
static volatile float  s_test_kd     = 0.0f;
static volatile float  s_test_target = 0.0f;    /* 目标角度偏差 */

static float s_test_start_yaw = 0.0f;           /* 进入测试时的 yaw 零点 */
static float s_test_integral  = 0.0f;
static float s_test_last_derr = 0.0f;
static volatile float  s_test_derr = 0.0f;      /* 当前偏差，给页面显示 */
static volatile uint32 s_test_ms = 0;
static volatile uint8  s_test_settled = 0;

//==================== 工具 ====================

/* 把角度折到 -180 ~ +180。
 *
 * 为什么每个差值都要折:
 *   陀螺积分出的 yaw 在 0/360 附近会跳变。
 *   比如起点 350°，现在 10°，raw 差值 = -340°，实际只转了 +20°。
 *   不折的话，判据 "|Δ| < 25" 会把 -340 判成"没转回来"，
 *   判据 "|Δ| > 60" 又会误触发。折一次就正常了。
 *
 * 用 fmodf 而不是 if 加减 360:
 *   差值理论上限是 ±360，但万一 yaw 本身有 unwrap 越界，if 只减一次不够。
 *   fmodf 一次到位。
 */
static float wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f)
    {
        a += 360.0f;
    }
    return a - 180.0f;
}

//==================== 对外接口 ====================

void island_init(void)
{
    s_st         = ISLAND_ST_IDLE;
    s_start_yaw  = 0.0f;
    s_vision_on  = 0;
    s_side       = 0;
    s_latched_side = 0;
    s_exit_armed = 0;
    s_running_ms = 0;
    s_after_ms   = 0;
    s_exit_req   = 0;
    s_delta_yaw  = 0.0f;
    s_after_turn = 0.0f;
    s_after_integral = 0.0f;
    s_lap_deg     = 0.0f;
    s_last_delta  = 0.0f;
    s_vis_valid   = 0;
    s_vis_x       = -1;
    s_handoff_ms  = 0;
    s_settle_ms   = 0;
    s_after_last_delta = 0.0f;
    s_force_exit  = 0;
    s_stall_ms    = 0;
    s_stall_lap_deg = 0.0f;

    /* 测试台：参数保持默认值不清，只清运行态。
     * 这样从别的页面切回来时上次调的 KP/KI/KD 还在。 */
    s_test_enter_req = 0;
    s_test_exit_req  = 0;
    s_test_start_yaw = 0.0f;
    s_test_integral  = 0.0f;
    s_test_last_derr = 0.0f;
    s_test_derr      = 0.0f;
    s_test_ms        = 0;
    s_test_settled   = 0;
}

void island_set_vision_probe(int valid, int x)
{
    s_vis_valid = (valid != 0) ? 1u : 0u;
    s_vis_x     = x;
}

/* 视觉是否已经准备好交接。
 *
 * 三条件全满足才算准备好：
 *   1) err 有效（不是丢线帧）
 *   2) 有前瞻点（g_look_x >= 0）
 *   3) 前瞻点没偏离画面中心太远（否则多半看到了内环或旁边的线）
 *
 * 图像宽 188，中心 94。正常直道前瞻点约 90~100。 */
static uint8 island_vision_ready(void)
{
    int d;

    if (!s_vis_valid)
    {
        return 0;
    }
    if (s_vis_x < 0)
    {
        return 0;
    }
    d = s_vis_x - 94;
    if (d < 0)
    {
        d = -d;
    }
    return (d <= ISLAND_HANDOFF_CX) ? 1u : 0u;
}

void island_set_vision_on(int on)
{
    s_vision_on = (on != 0) ? 1u : 0u;
}

void island_set_side(int side)
{
    if (side > 0)      { s_side = 1; }
    else if (side < 0) { s_side = -1; }
    else               { s_side = 0; }
}

uint8 island_take_exit_request(void)
{
    uint8 r = s_exit_req;

    s_exit_req = 0;         /* 读过就清，避免视觉被反复通知 */
    return r;
}

island_state_enum island_get_state(void)
{
    return s_st;
}

float island_get_delta_yaw(void)
{
    return s_delta_yaw;
}

uint8 island_is_exit_armed(void)
{
    return s_exit_armed;
}

float island_get_lap_deg(void)
{
    return s_lap_deg;
}

/* ==========================================================================
 * 角度环测试台
 * ========================================================================== */

void island_test_enter(float target_deg)
{
    /* 只登记请求，真正的状态切换在 island_tick() 里做。
     *
     * 为什么不在主循环里直接改 s_st：
     *   中断可能正在 switch(s_st)，主循环这时候写会造成
     *   "已经进了新状态但这一周期的分支还是旧的"。
     *   统一由中断自己切换，状态机始终单线程推进。 */
    s_test_enter_target = target_deg;
    s_test_target       = target_deg;
    s_test_enter_req    = 1;
}

void island_test_exit(void)
{
    /* 只置请求位，由 island_tick() 在中断里完成状态切换。
     * 主循环直接写 s_st 会和中断里的 switch 打架。 */
    s_test_exit_req = 1;
}

uint8 island_test_active(void)
{
    return (ISLAND_ST_TEST == s_st) ? 1u : 0u;
}

void island_test_set_param(float kp, float ki, float kd,
                           float base_rpm, float target_deg)
{
    /* base_rpm 这里不保存：基础速度直接走 ctrl_set_cruise()，
     * 由测试页负责，island.c 不重复维护一份。
     * 保留形参是为了接口稳定、调用处一眼看得出这是"整组参数"。 */
    (void)base_rpm;

    s_test_kp     = kp;
    s_test_ki     = ki;
    s_test_kd     = kd;
    s_test_target = target_deg;
}

float island_test_get_error(void)
{
    return s_test_derr;
}

uint32 island_test_get_elapsed_ms(void)
{
    return s_test_ms;
}

uint8 island_test_is_settled(void)
{
    return s_test_settled;
}

/* --------------------------------------------------------------------------
 * 转向混合（ctrl_tick 每 4ms 调一次）
 *
 * 返回 0~1 的权重：
 *   0   = 完全用视觉 PID
 *   1   = 完全用 yaw 锁定
 *   中间 = 交接期的线性混合
 *
 * 只在 AFTER 阶段返回非 0。
 * RUNNING 阶段仍然走视觉 —— 你实测环内视觉效果还行，不动它。
 * -------------------------------------------------------------------------- */
float island_get_turn_blend(float *yaw_turn)
{
    float w = 0.0f;

    if (ISLAND_ST_AFTER == s_st)
    {
        /* AFTER 全程权重恒为 1：视觉完全让位，角度环独占转向。
         *
         * AFTER 没有固定时长，一直撑到角度收敛（或 MAX_MS 兜底），
         * 期间视觉不参与。这正是设计意图——
         * 角度没收敛之前视觉不该插手。 */
        w = 1.0f;
    }
    else if (ISLAND_ST_TEST == s_st)
    {
        /* 测试台同样独占转向，否则视觉 PID 会把角度环的响应搅乱，
         * 调出来的参数就没有意义了。 */
        w = 1.0f;
    }
    else if (ISLAND_ST_HANDOFF == s_st)
    {
        /* 渐变交接：从 1 线性降到 0。
         * s_handoff_ms == 0 时 w = 1（全 yaw）；
         * s_handoff_ms >= ISLAND_HANDOFF_MS 时 w = 0（全视觉）。 */
        if (s_handoff_ms < ISLAND_HANDOFF_MS)
        {
            w = 1.0f - (float)s_handoff_ms / (float)ISLAND_HANDOFF_MS;
        }
        else
        {
            w = 0.0f;
        }
    }
    else
    {
        s_after_turn = 0.0f;
    }

    if (yaw_turn)
    {
        *yaw_turn = s_after_turn;
    }
    return w;
}

/* --------------------------------------------------------------------------
 * 速度缩放
 *
 * RUNNING 降速：环内视野遮挡重，慢一点视觉稳得住。
 * AFTER   保持 ISLAND_SPEED_AFTER 直到交接：角度环在修正期间
 *         速度不能提前恢复，否则转向力矩不够、收敛不了。
 *         速度恢复交给 HANDOFF 之后的 IDLE（返回 1.0）。
 * -------------------------------------------------------------------------- */
float island_get_speed_scale(void)
{
    if (ISLAND_ST_RUNNING == s_st)
    {
        return ISLAND_SPEED_RUNNING;
    }

    if (ISLAND_ST_AFTER == s_st)
    {
        return ISLAND_SPEED_AFTER;
    }

    /* 测试台用自己设定的基础速度。
     *
     * 这里不再读 ctrl_get_cruise() 换算比例：两者都跑在 TIM7 中断里、
     * ctrl 的 base 也是同一周期的 ctrl_cruise，直接返回 1.0 让
     * base = cruise，然后由测试页把 cruise 设成想要的基础速度即可。
     * 这样 island.c 不必依赖 ctrl 的内部量。 */
    if (ISLAND_ST_TEST == s_st)
    {
        return 1.0f;
    }

    /* HANDOFF 及 IDLE 阶段速度恢复 1.0，和转向渐变同步。 */
    return 1.0f;
}

/* --------------------------------------------------------------------------
 * 状态机主体。每 CTRL_PERIOD_MS 调一次。
 * -------------------------------------------------------------------------- */
void island_tick(void)
{
    imu_t ang;
    uint8 have_yaw;
    float delta;
    float exit_deg;         /* 出岛判定门限，按左右环岛选值 */

    /* ---- 先读 yaw。读不到就什么都不做，保持当前状态 ----
     *
     * 为什么不在读不到时退出:
     *   软件 I2C 偶发丢一帧很常见（主循环被视觉抢走几个 ms）。
     *   一次读失败就退出环岛状态，车会在环里突然交回视觉巡线、甩出去。
     *   保留状态，下一周期再读。真长时间坏掉由 ISLAND_TIMEOUT_MS 兜底。 */
    have_yaw = (hw_imu_get_angle(&ang) == 0);

    /* ---- 测试台请求：优先于常规状态机 ----
     *
     * 放在 switch 之前统一处理，理由和 island_test_enter() 的注释一样：
     * 状态切换只在中断这一条线程里发生，不会有中间态被别处看到。
     *
     * 读不到 yaw 时不清请求位，下一周期（4ms 后）再试——
     * 测试页刚按下按键、IMU 恰好丢一帧不该让整个请求消失。 */
    if (s_test_enter_req)
    {
        if (have_yaw)
        {
            s_test_enter_req  = 0;
            s_test_start_yaw  = ang.yaw;
            s_test_target     = s_test_enter_target;
            s_test_integral   = 0.0f;
            s_test_last_derr  = 0.0f;
            s_test_derr       = s_test_target;
            s_test_ms         = 0;
            s_test_settled    = 0;
            s_after_turn      = 0.0f;
            s_delta_yaw       = 0.0f;
            s_st              = ISLAND_ST_TEST;
        }
    }

    if (s_test_exit_req)
    {
        s_test_exit_req = 0;

        if (ISLAND_ST_TEST == s_st)
        {
            s_st         = ISLAND_ST_IDLE;
            s_after_turn = 0.0f;
            s_delta_yaw  = 0.0f;
        }
    }

    switch (s_st)
    {
        //==================================================================
        case ISLAND_ST_IDLE:
        //==================================================================
        {
            s_running_ms = 0;
            s_after_ms   = 0;
            s_exit_armed = 0;
            s_delta_yaw  = 0.0f;
            s_after_turn = 0.0f;
            s_after_integral = 0.0f;

            if (!s_vision_on)
            {
                break;                  /* 视觉还没说进环，什么都不做 */
            }

            if (!have_yaw)
            {
                break;                  /* 视觉说进环了，但读不到 yaw。
                                         * 不记起点 —— 记 0 会让后面全错。
                                         * 等下一周期读到再记。 */
            }

            /* ---- 记起点，进 RUNNING ---- */
            s_start_yaw  = ang.yaw;
            s_delta_yaw  = 0.0f;
            s_exit_armed = 0;
            s_running_ms = 0;
            s_lap_deg     = 0.0f;       /* 累计转角从 0 开始 */
            s_last_delta  = 0.0f;
            s_force_exit  = 0;          /* 清掉上一次环岛残留的强制出口标记 */
            s_stall_ms    = 0;
            s_stall_lap_deg = 0.0f;
            s_latched_side = s_side;    /* 锁存方向，出岛时选门限用 */
            s_st         = ISLAND_ST_RUNNING;
            break;
        }

        //==================================================================
        case ISLAND_ST_RUNNING:
        //==================================================================
        {
            if (!have_yaw)
            {
                /* 同上：读不到就保持，不动判据 */
                break;
            }

            /* 相对入环起点的已转角度 */
            delta = wrap180(ang.yaw - s_start_yaw);
            s_delta_yaw = delta;

            /* ---- 累计转角 ----
             *
             * 累加的是"本周期实际转了多少"（|delta - 上一周期 delta|），
             * 不是朝向差本身。这样即使 delta 来回绕，累计量也一直增长。
             *
             * 为什么要折一次再减：
             *   上一周期的 delta 可能在这边 -179，这一周期到 +179，
             *   raw 差值 -358，实际只转了 +2 度。wrap180 折完才对。 */
            s_lap_deg += fabsf(wrap180(delta - s_last_delta));
            s_last_delta = delta;

            if (s_running_ms < 0xFFFFFFFFu)
            {
                s_running_ms += CTRL_PERIOD_MS;
            }

            /* ---- 一级判据：真的转进去了 ---- */
            if (!s_exit_armed)
            {
                if (fabsf(delta) > ISLAND_ENTER_DEG)
                {
                    s_exit_armed = 1;
                }
                /* 一级没过之前，无论 delta 多小都不判出岛。
                 * 这段就是"刚进环 Δyaw≈0"的误判窗口，必须跳过。 */
                break;
            }

            /* ---- 二级判据：转回来了 ----
             *
             * 两个条件必须同时满足：
             *   a) 车头方向回到入环朝向附近
             *   b) 累计真的转过一大圈
             *
             * 只满足 a 的情况：车在环里绕，每一圈都会经过"车头 ≈ 入环朝向"，
             * 那时如果直接触发就会在奇怪的位置加速（出口后 90 度等）。
             * 加上 b 之后，必须累计满 300 度才有资格，误触发被排除。
             *
             * 这一段同时服务两条出口路径：
             *   正常路径：第一圈扫过窗口，delta 自然回零
             *   超时路径：s_force_exit 已置 1，等下一圈扫过同一个窗口
             * 两者都需要 s_lap_deg >= 300，此时这个条件早就满足，
             * 相当于只靠 a 决定，出岛点始终在环岛出口的物理位置。 */
            /* 2026-11-29: 左右环岛出岛门限分开，并从 TRACK 页调参项读取
             * （TUNE_ISLE_EXIT_L / TUNE_ISLE_EXIT_R，单位度）。
             * 方向未知时用右环岛的值（较宽松），宁可晚一点出也不要在环里绕圈。
             * 为什么放在 here 而不是每次进 RUNNING 读：
             *   调参是在 TRACK 页停车时做的，不会在环岛中途改，
             *   但放这里能保证"改了立刻生效"，不必重进一次环岛。 */
            exit_deg = (s_latched_side < 0) ? tune_get(TUNE_ISLE_EXIT_L)
                                            : tune_get(TUNE_ISLE_EXIT_R);

            if ((fabsf(delta) < exit_deg) &&
                (s_lap_deg >= ISLAND_LAP_MIN_DEG))
            {
                s_st              = ISLAND_ST_AFTER;
                s_after_ms        = 0;
                s_settle_ms       = 0;
                s_after_last_delta = delta;
                s_exit_req        = 1;    /* 通知视觉清 g_island_on */
                break;
            }

            /* ---- 三级：超时兜底（2026-11-28 改）----
             *
             * 原来：超时立刻进 AFTER。因为超时那一刻 delta 是任意值
             *       （实测 98 度），角度环直接打满舵，车在环内被甩出去。
             *
             * 现在：只置 s_force_exit，继续在环内巡线，
             *       等下面二级判据的下一个出口窗口自然触发。
             *
             * 为什么这样能兜住：
             *   delta = wrap180(yaw - start) 是 360 度周期的，
             *   车只要还在转，每绕一圈 |delta| 必然重新扫过 0 附近。
             *   所以"等下一个窗口"最多再等一圈，不会无限等。
             *
             * 为什么置位后仍要求 s_lap_deg >= ISLAND_LAP_MIN_DEG：
             *   沿用原有防误触发的闸。超时至少 12 秒，车早就转过 300 度，
             *   这个条件在超时场景下必然满足，留着只是为了让两条出口路径
             *   共用同一段判据代码，不引入第二套条件。 */
            if (s_running_ms > ISLAND_TIMEOUT_MS)
            {
                if (!s_force_exit)
                {
                    /* 第一次超时：记下当前累计角作为卡死检测的基准。
                     * 不在这里记的话基准还是 0，下一秒会算出
                     * "涨了几百度"从而漏掉第一次卡死判断。 */
                    s_stall_lap_deg = s_lap_deg;
                    s_stall_ms      = 0;
                }
                s_force_exit = 1;
            }

            /* ---- 四级：极端兜底（车真的卡死了）----
             *
             * 三级之后还在等窗口。如果车根本不是"在绕圈"而是
             * 卡住不动（撞墙、轮子打滑、车头卡在岛壁上），
             * delta 就不再变化，窗口永远等不到。
             *
             * 判据用"s_lap_deg 在最近一秒内涨了没有"：
             *   正常绕圈时 60 度/秒，1 秒至少涨几十度；
             *   卡死时增量接近 0。
             *
             * 处理方式：放弃本次环岛，直接回 IDLE 交回视觉。
             * 不选 AFTER 是因为车没在动，角度环打舵只会原地磨胎。 */
            if (s_force_exit)
            {
                float lap_delta = s_lap_deg - s_stall_lap_deg;

                s_stall_ms += CTRL_PERIOD_MS;

                if (s_stall_ms >= 1000u)
                {
                    if (lap_delta < 5.0f)       /* 1 秒转不到 5 度 = 卡死 */
                    {
                        s_st             = ISLAND_ST_IDLE;
                        s_exit_armed     = 0;
                        s_delta_yaw      = 0.0f;
                        s_after_turn     = 0.0f;
                        s_after_integral = 0.0f;
                        s_running_ms     = 0;
                        s_lap_deg        = 0.0f;
                        s_force_exit     = 0;
                        s_exit_req       = 1;       /* 让视觉也清掉环岛状态 */
                        break;
                    }

                    /* 还在转，重新取基准继续观察下一秒 */
                    s_stall_ms      = 0;
                    s_stall_lap_deg = s_lap_deg;
                }
            }
            break;
        }

        //==================================================================
        case ISLAND_ST_AFTER:
        //==================================================================
        {
            /* ------------------------------------------------------------------
             * 出岛动作：yaw 角度环，不看视觉
             *
             * 设计意图（2026-11-28 改）：
             *   出岛后把车头拉回"入环前的朝向"并**真正收敛**，
             *   收敛了才交回视觉。AFTER 的时长不是固定的，
             *   而是由角度环自己的收敛情况决定 ——
             *   KP 从此是出岛的主控制，不是判据的附属收尾。
             *
             * 为什么必须 yaw 锁朝向：
             *   出岛那一刻视觉看到的是环岛出口的弧线，err 指向弧线切线
             *   方向而不是直道方向。直接交回视觉，车会跟着弧线甩出去。
             *
             * 两条时间约束（见下方交接条件）：
             *   角度收敛（SETTLE）即可交接，没有最短时长
             *   ISLAND_AFTER_MAX_MS 最长，角度收敛不了时的兜底
             * ------------------------------------------------------------------ */

            if (s_after_ms < 0xFFFFFFFFu)
            {
                s_after_ms += CTRL_PERIOD_MS;
            }

            /* 读不到 yaw 就直接结束 AFTER，交回视觉。
             * 硬撑着用上一帧的 delta 继续打角，可能把车拐进沟里。 */
            if (!have_yaw)
            {
                s_st         = ISLAND_ST_IDLE;
                s_exit_armed = 0;
                s_delta_yaw  = 0.0f;
                s_after_turn = 0.0f;
                s_after_integral = 0.0f;
                break;
            }

            delta = wrap180(ang.yaw - s_start_yaw);
            s_delta_yaw = delta;

            /* ---- 积分项累加 ----
             *
             * 累加的是 delta（度）乘以 dt（秒），
             * 得到"度·秒"，乘以 KI 后和 KP*delta 量纲一致（都是 RPM）。
             *
             * 防饱和：限制在 +-ISLAND_AFTER_INT_MAX。
             * 不限制的话，如果 delta 长时间偏一个方向（比如车卡住），
             * 积分会涨到天文数字，AFTER 结束后突然释放，把车甩出去。
             */
            {
                float dt = (float)CTRL_PERIOD_MS * 0.001f;

                s_after_integral += delta * dt;

                if (s_after_integral >  ISLAND_AFTER_INT_MAX) {
                    s_after_integral =  ISLAND_AFTER_INT_MAX;
                }
                if (s_after_integral < -ISLAND_AFTER_INT_MAX) {
                    s_after_integral = -ISLAND_AFTER_INT_MAX;
                }
            }

            /* ---- yaw -> turn: P + I + D ----
             *
             * P 项: 快速响应大偏差（delta = 20 度 -> 700 RPM）
             * I 项: 慢慢消除小偏差（delta = 3 度时 P 只有 105 RPM，
             *       但积分会持续累加直到够用）
             * D 项: 抑制过冲。默认 Kd=0，见 island.h 的 ISLAND_AFTER_KD。
             *       不除 dt，单位是 RPM/(度/周期)，周期固定 4ms。
             *
             * 符号见 island.h 的 ISLAND_YAW_TURN_SIGN 注释。
             * 积分项和微分项用同样的符号，方向才一致。 */
            {
                float d_term = ISLAND_AFTER_KD *
                               wrap180(delta - s_after_last_delta);

                s_after_last_delta = delta;

                s_after_turn = ISLAND_YAW_TURN_SIGN *
                               (ISLAND_AFTER_KP * delta +
                                ISLAND_AFTER_KI * s_after_integral +
                                d_term);
            }

            /* ---- 收敛计时（2026-11-28 新增）----
             *
             * 角度环什么时候算"到位"：|delta| 连续
             * ISLAND_AFTER_SETTLE_MS 都小于 ISLAND_AFTER_SETTLE_DEG。
             * 中间任何一帧超出去就清零重来，防止"恰好扫过 0 度"
             * 的瞬时帧骗过判据。
             *
             * 这就是 B 方案的核心：AFTER 的时长不再固定，
             * 而是由角度环自己的收敛情况决定 —— 角度真回到入环朝向
             * 才交回视觉，KP 从此是出岛的主控制而不是收尾。 */
            if (fabsf(delta) < ISLAND_AFTER_SETTLE_DEG)
            {
                if (s_settle_ms < 0xFFFFFFFFu)
                {
                    s_settle_ms += CTRL_PERIOD_MS;
                }
            }
            else
            {
                s_settle_ms = 0;
            }

            /* ---- 交接条件：角度收敛 + 视觉门禁 ----
             *
             * 2026-11-28 第二次改：去掉"最短时长"约束。
             *
             * 出岛动作现在完全由角度环自己的收敛情况决定 ——
             * 车头一回到入环朝向附近（|delta| 连续 SETTLE_MS
             * 都在 SETTLE_DEG 以内）就立刻交回视觉巡线，
             * 不再空等固定时间。
             *
             * 为什么去掉：
             *   固定时长是开环的。车头早就对准了还要继续等，
             *   期间角度环一直在小幅修正，白白消耗出口段的距离；
             *   速度突增也因此被推迟到出口之后才出现 ——
             *   正是"出岛不干脆"的直接原因。
             *
             * 安全性由视觉门禁保证：
             *   角度收敛但视觉看到的是内环（track_x 偏离画面中心）
             *   时仍然继续用角度环撑着，直到视觉回到正常直道，
             *   或撑满 ISLAND_AFTER_MAX_MS 强制交接。
             *
             * 最短作用时间：s_settle_ms 本身要累计 SETTLE_MS
             * 才置位，所以至少也有 100ms 的角度环控制。 */
            if ((s_settle_ms >= ISLAND_AFTER_SETTLE_MS) &&
                (island_vision_ready() || (s_after_ms >= ISLAND_AFTER_MAX_MS)))
            {
                s_st         = ISLAND_ST_HANDOFF;
                s_handoff_ms = 0;
                s_exit_armed = 0;
                break;
            }

            /* 交接的平滑改由 HANDOFF 状态的权重渐变统一承担
             * （见 island_get_turn_blend），这里不再做末尾衰减 ——
             * 衰减是按时长算的，而 AFTER 现在时长不确定，
             * 两套平滑机制叠加会让 turn 提前变弱、收敛更慢。 */
            break;
        }

        //==================================================================
        case ISLAND_ST_HANDOFF:
        //==================================================================
        {
            /* 渐变交接：yaw 权重从 1 线性降到 0，视觉平滑接管。
             *
             * 为什么还要渐变（门禁已经保证了视觉质量）：
             *   门禁只看"前瞻点位置对不对"，管不了 err 的具体数值。
             *   视觉给的第一帧 err 可能仍然偏大，
             *   硬切会让 turn 在一帧内跳变，车头摆一下。
             *   300ms 的线性过渡把这个跳变摊平。
             *
             * 为什么不用继续算 yaw 闭环：
             *   这段时间 s_after_turn 保持交接那一刻的值（冻结），
             *   由 island_get_turn_blend() 逐周期按权重混合。
             *   这样即使车在动，yaw 分量也是平滑退出而不是追着变。 */

            if (s_handoff_ms < 0xFFFFFFFFu)
            {
                s_handoff_ms += CTRL_PERIOD_MS;
            }

            if (s_handoff_ms >= ISLAND_HANDOFF_MS)
            {
                s_st         = ISLAND_ST_IDLE;
                s_delta_yaw  = 0.0f;
                s_after_turn = 0.0f;
                s_after_integral = 0.0f;
                s_running_ms = 0;
                s_after_ms   = 0;
            }
            break;
        }

        //==================================================================
        case ISLAND_ST_TEST:
        //==================================================================
        {
            /* 角度环测试台。
             *
             * 与 AFTER 的区别：
             *   参数读测试页那一组（s_test_*），不读 ISLAND_AFTER_*
             *   没有"收敛才退出"，由测试页随时结束
             *   速度缩放单独给（island_get_speed_scale 里处理）
             *
             * 相同的部分：
             *   同一个 island_tick()、同一个 4ms 周期、
             *   同样的 wrap180 / 符号约定 / 积分限幅 / 死区之外的处理。
             *   所以这里调出的增益可以直接搬去 ISLAND_AFTER_KP/KI/KD。 */

            if (!have_yaw)
            {
                break;      /* 丢一帧不动，保持上一周期的 turn */
            }

            if (s_test_ms < 0xFFFFFFFFu)
            {
                s_test_ms += CTRL_PERIOD_MS;
            }

            /* 误差 = 目标偏差 - 当前相对角度
             *
             * 符号：s_test_derr > 0 表示"还需要往正方向转"，
             * 和 AFTER 的 delta 含义一致（delta 是已转过的角度）。
             * 所以 s_after_turn 直接沿用同一套符号公式。 */
            {
                float rel   = wrap180(ang.yaw - s_test_start_yaw);
                float derr  = wrap180(s_test_target - rel);
                float dterm;

                s_test_derr = derr;
                s_delta_yaw = rel;

                /* 积分项：单位和 AFTER 一致（度*秒） */
                s_test_integral += derr * ((float)CTRL_PERIOD_MS * 0.001f);
                if (s_test_integral >  ISLAND_AFTER_INT_MAX) {
                    s_test_integral =  ISLAND_AFTER_INT_MAX;
                }
                if (s_test_integral < -ISLAND_AFTER_INT_MAX) {
                    s_test_integral = -ISLAND_AFTER_INT_MAX;
                }

                /* 微分项：同 ISLAND_AFTER_KD，不除 dt */
                dterm = s_test_kd * wrap180(derr - s_test_last_derr);
                s_test_last_derr = derr;

                /* 收敛标志：进过 3 度以内就一直保持，给页面显示"到位" */
                if (fabsf(derr) < ISLAND_AFTER_SETTLE_DEG)
                {
                    s_test_settled = 1;
                }

                s_after_turn = ISLAND_YAW_TURN_SIGN *
                               (s_test_kp * derr +
                                s_test_ki * s_test_integral +
                                dterm);
            }
            break;
        }

        //==================================================================
        default:
        //==================================================================
        {
            s_st = ISLAND_ST_IDLE;
            break;
        }
    }
}
