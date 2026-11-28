#include "task_angle.h"
#include "app_ui.h"
#include "algorithm/island.h"
#include "algorithm/ctrl.h"
#include "algorithm/tune.h"
#include "algorithm/chassis.h"

/* ==========================================================================
 * 角度环测试页
 * --------------------------------------------------------------------------
 * 这个页面不碰摄像头，误差来自 IMU 积分出来的 yaw。
 *
 * 关键设计：所有计算都通过 island_test_*() 交给 island.c，
 * 在 TIM7 4ms 中断里执行 —— 和出岛动作（ISLAND_ST_AFTER）是同一份代码、
 * 同一个周期。所以这里调出来的 KP/KI/KD 可以原样搬去 island.h。
 *
 * 如果改成在主循环里自己算 PID（20ms 一次），调出来的增益
 * 挪到 4ms 的中断里会等效放大 5 倍的 D 增益、缩小 5 倍的 I 增益，
 * 完全不准。
 *
 * 安全性：
 *   BASE 默认 800 RPM（约 0.4m/s，低速）。车会边转边走，
 *   第一次试建议架空车轮，确认方向对了再落地。
 *   按 MID 随时停。
 * ========================================================================== */

//==================== 参数表 ====================
#define ANGLE_PARAM_COUNT   (5)

#define ANGLE_IDX_KP        (0)
#define ANGLE_IDX_KI        (1)
#define ANGLE_IDX_KD        (2)
#define ANGLE_IDX_BASE      (3)
#define ANGLE_IDX_TGT       (4)

typedef struct
{
    const char *name;
    float       min;
    float       max;
    float       step;
    uint8       is_int;     /* 1 = 显示成整数（BASE / TGT） */
} angle_param_t;

static const angle_param_t angle_params[ANGLE_PARAM_COUNT] =
{
    { "KP",     0.0f, 300.0f,   1.0f, 0 },
    { "KI",     0.0f, 200.0f,   0.5f, 0 },
    { "KD",     0.0f, 200.0f,   0.5f, 0 },
    /* BASE 下限 600 是 ctrl_set_cruise() 的硬下限。
     * 想少往前走、多原地转，就把 KP 调大、TGT 调小，
     * 不要指望 BASE=0 —— 控制层不接受，且低速时速度环更抖。 */
    { "BASE", 600.0f, 2500.0f, 50.0f, 1 },
    { "TGT", -180.0f, 180.0f,  15.0f, 1 },
};

//==================== 页面状态 ====================
static int8   angle_sel      = ANGLE_IDX_KP;
static uint8  angle_running  = 0;
static uint8  angle_right_last = 0;   /* RIGHT 松手沿检测 */
static uint8  angle_wait_start = 0;   /* LOST 回落的两圈标记 */
static uint32 angle_last_ms  = 0;

/* 当前参数值。默认值和 island.c 里 ANGLE 默认一致，
 * 但这里是独立的一份，页面退出不影响出岛参数。 */
static float angle_val[ANGLE_PARAM_COUNT] =
{
    30.0f,      /* KP   —— 等于 ISLAND_AFTER_KP */
    0.0f,       /* KI */
    0.0f,       /* KD */
    800.0f,     /* BASE —— 约 0.4m/s，低速便于观察 */
    90.0f,      /* TGT  —— 默认测 90 度阶跃 */
};

//==================== 字符串小工具 ====================
#define ANGLE_BUF_LIMIT     (20)

static uint8 angle_put_int(char *buf, uint8 n, int32 v)
{
    char   tmp[12];
    uint8  len = 0;
    uint32 u;

    if (v < 0) { u = (uint32)(-v); }
    else       { u = (uint32)v;  }

    if (0 == u)
    {
        tmp[len ++] = '0';
    }
    while (0 != u)
    {
        tmp[len ++] = (char)('0' + (u % 10));
        u /= 10;
    }

    if (v < 0)
    {
        if (n + 1 + len > ANGLE_BUF_LIMIT) return ANGLE_BUF_LIMIT;
        buf[n ++] = '-';
    }
    else
    {
        if (n + len > ANGLE_BUF_LIMIT) return ANGLE_BUF_LIMIT;
    }

    while (0 != len)
    {
        buf[n ++] = tmp[-- len];
    }
    return n;
}

/* 一位小数，v10 是放大 10 倍后的整数。 123 -> "12.3"，-123 -> "-12.3" */
static uint8 angle_put_f1(char *buf, uint8 n, int32 v10)
{
    uint8 neg = 0;
    int32 u;

    if (v10 < 0) { neg = 1; u = -v10; }
    else         { u = v10;  }

    if (neg)
    {
        if (n + 1 > ANGLE_BUF_LIMIT) return ANGLE_BUF_LIMIT;
        buf[n ++] = '-';
    }

    /* 整数部分：u/10 一定非负，交给 angle_put_int 不会再加符号 */
    n = angle_put_int(buf, n, u / 10);
    if (n + 2 > ANGLE_BUF_LIMIT) return ANGLE_BUF_LIMIT;
    buf[n ++] = '.';
    buf[n ++] = (char)('0' + (u % 10));
    return n;
}

static uint8 angle_put_str(char *buf, uint8 n, const char *s)
{
    while (*s && n < ANGLE_BUF_LIMIT)
    {
        buf[n ++] = *s ++;
    }
    return n;
}

static void angle_pad(char *buf, uint8 n)
{
    while (n < ANGLE_BUF_LIMIT)
    {
        buf[n ++] = ' ';
    }
    buf[n] = '\0';
}

/* 参数值 -> 字符串（调用方给至少 12 字节）
 *
 * 注意必须在这里补 '\0'：angle_put_* 系列只返回长度不写结束符，
 * 不补的话下面 angle_put_str(buf, n, val) 会一直读到栈上垃圾。 */
static void angle_val_str(int idx, char *buf)
{
    float v = angle_val[idx];
    uint8 n;

    if (angle_params[idx].is_int)
    {
        int32 iv = (int32)(v + ((v < 0.0f) ? -0.5f : 0.5f));

        n = angle_put_int(buf, 0, iv);
    }
    else
    {
        int32 v10 = (int32)(v * 10.0f + 0.5f);

        n = angle_put_f1(buf, 0, v10);
    }

    if (n >= ANGLE_BUF_LIMIT)
    {
        n = ANGLE_BUF_LIMIT - 1;
    }
    buf[n] = '\0';
}

//==================== 绘图 ====================
#define ANGLE_ROW_Y0        (24)
#define ANGLE_ROW_STEP      (14)
#define ANGLE_STATUS_Y0     (98)
#define ANGLE_STATUS_STEP   (12)

static void angle_draw_row(int idx)
{
    char  buf[ANGLE_BUF_LIMIT + 2];
    char  val[12];
    uint8 n = 0;
    uint8 i;

    /* 第一列：选中标记 */
    buf[n ++] = (idx == angle_sel) ? '>' : ' ';

    /* 第二列：参数名，固定 7 字符宽 */
    for (i = 0; angle_params[idx].name[i] && i < 7; i ++)
    {
        buf[n ++] = angle_params[idx].name[i];
    }
    while (i < 7)
    {
        buf[n ++] = ' ';
        i ++;
    }
    buf[n ++] = ' ';

    /* 第三列：值 */
    angle_val_str(idx, val);
    n = angle_put_str(buf, n, val);

    angle_pad(buf, n);

    tft180_set_font(TFT180_6X8_FONT);
    tft180_set_color((idx == angle_sel) ? RGB565_YELLOW : UI_PEN, UI_BG);
    tft180_show_string(0, ANGLE_ROW_Y0 + idx * ANGLE_ROW_STEP, buf);
    tft180_set_color(UI_PEN, UI_BG);
}

static void angle_draw_all_rows(void)
{
    int i;

    for (i = 0; i < ANGLE_PARAM_COUNT; i ++)
    {
        angle_draw_row(i);
    }
}

static void angle_draw_status(void)
{
    char  buf[ANGLE_BUF_LIMIT + 2];
    uint8 n = 0;

    //---- 第 1 行：当前误差 + 已运行时间 ----
    n = angle_put_str(buf, n, "E");
    n = angle_put_f1(buf, n, (int32)(island_test_get_error() * 10.0f));
    n = angle_put_str(buf, n, " T");
    n = angle_put_int(buf, n, (int32)(island_test_get_elapsed_ms() / 100u));
    n = angle_put_str(buf, n, "x0.1s");
    angle_pad(buf, n);

    tft180_set_font(TFT180_6X8_FONT);
    tft180_set_color(UI_PEN, UI_BG);
    tft180_show_string(0, ANGLE_STATUS_Y0, buf);

    //---- 第 2 行：运行状态 ----
    n = 0;
    if (!angle_running)
    {
        n = angle_put_str(buf, n, "READY  R:Run");
    }
    else if (island_test_is_settled())
    {
        n = angle_put_str(buf, n, "SETTLED <3deg");
    }
    else
    {
        n = angle_put_str(buf, n, "RUNNING");
    }
    angle_pad(buf, n);

    tft180_set_color(angle_running ? RGB565_GREEN : UI_PEN, UI_BG);
    tft180_show_string(0, ANGLE_STATUS_Y0 + ANGLE_STATUS_STEP, buf);
    tft180_set_color(UI_PEN, UI_BG);
}

static void angle_draw_footer(void)
{
    ui_draw_footer_line(0, "U/D:Sel S1:M- R:M+");
    ui_draw_footer_line(1, "R:Run  L:Back");
}

//==================== 参数下发 ====================
/* 把页面上的参数推给 island.c。
 * 运行中也可以改，下一周期（4ms）生效。
 *
 * BASE 同时写进 ctrl 的巡航速度：
 *   island_get_speed_scale() 在 TEST 下返回 1.0，
 *   所以 ctrl 的 base 就等于 ctrl_cruise，也就是这里的 BASE。 */
static void angle_push_param(void)
{
    island_test_set_param(angle_val[ANGLE_IDX_KP],
                          angle_val[ANGLE_IDX_KI],
                          angle_val[ANGLE_IDX_KD],
                          angle_val[ANGLE_IDX_BASE],
                          angle_val[ANGLE_IDX_TGT]);

    ctrl_set_cruise(angle_val[ANGLE_IDX_BASE]);
}

//==================== 页面接口 ====================

void task_angle_show(void)
{
    angle_running = 0;
    angle_right_last = 0;
    angle_wait_start = 0;
    angle_sel = ANGLE_IDX_KP;
    angle_last_ms = ui_tick_get();

    /* 进页面先把控制停掉，避免上一页的 RUN 状态残留 */
    ctrl_stop();
    ctrl_set_cruise(tune_get(TUNE_CRUISE));

    ui_clear();
    ui_draw_title("ANGLE PID");
    angle_draw_all_rows();
    angle_draw_status();
    angle_draw_footer();
}

void task_angle_key(key_id_enum id)
{
    switch (id)
    {
        case KEY_ID_UP:
        {
            angle_sel --;
            if (angle_sel < 0)
            {
                angle_sel = ANGLE_PARAM_COUNT - 1;
            }
            angle_draw_all_rows();
            break;
        }

        case KEY_ID_DOWN:
        {
            angle_sel ++;
            if (angle_sel >= ANGLE_PARAM_COUNT)
            {
                angle_sel = 0;
            }
            angle_draw_all_rows();
            break;
        }

        case KEY_ID_S1:
        case KEY_ID_MID:
        {
            float step = angle_params[angle_sel].step;
            float v;

            /* MID 替代原来不可用的 S2 做"+1" */
            v = angle_val[angle_sel] +
                ((KEY_ID_MID == id) ? step : -step);

            if (v < angle_params[angle_sel].min) { v = angle_params[angle_sel].min; }
            if (v > angle_params[angle_sel].max) { v = angle_params[angle_sel].max; }

            angle_val[angle_sel] = v;
            angle_push_param();
            angle_draw_row(angle_sel);
            break;
        }

        default:
            break;
    }
}

void task_angle_run(void)
{
    uint8  id      = (uint8)hw_key_get();
    uint8  right_now = (KEY_ID_RIGHT == (key_id_enum)id) ? 1 : 0;

    /* ---- RIGHT：开始 / 停止（松手沿触发，和 TRACK 页一致）----
     *
     * 为什么用 RIGHT 而不是 MID：
     *   MID 已经拿去替代不可用的 S2 做"+1"了。
     *   RIGHT 在本页没有别的用途（LEFT 负责返回）。 */
    if (0 == right_now && 1 == angle_right_last)
    {
        if (angle_running)
        {
            angle_running = 0;
            island_test_exit();
            ctrl_stop();
        }
        else
        {
            angle_running = 1;

            /* 这里刻意不调 ctrl_stop()。
             *
             * ctrl_tick() 里 START 的先于 STOP 处理（ctrl.c 里两个
             * if 的顺序），同一周期既 stop 又 start 的结果是
             * 先进 RUN、再被打回 IDLE，测试永远起不来。
             *
             * 进页面时 task_angle_show() 已经停过一次，
             * 此刻状态稳定在 IDLE，直接 start 即可。
             * 万一还是起不来（例如停在 LOST），下面每圈的兜底会重试。 */
            angle_push_param();
            island_test_enter(angle_val[ANGLE_IDX_TGT]);
            ctrl_start();
        }
        angle_draw_status();
    }
    angle_right_last = right_now;

    if (!angle_running)
    {
        return;
    }

    /* ---- 喂一个"永远有效、误差为 0"的假视觉误差 ----
     *
     * 为什么要喂：
     *   ctrl_tick() 在 IDLE/STOPPED 状态直接 return，根本走不到
     *   island_tick()，角度环就不会被调用。
     *   喂 valid=1 让控制层保持 RUN，角度环才有执行环境。
     *
     * 为什么 err 填 0：
     *   视觉 PID 算出来的 turn = 0，随后 island_get_turn_blend()
     *   返回权重 1 把 turn 整个替换成角度环输出，视觉完全不干扰。
     *
     * 为什么不喂 0 会怎样：
     *   ctrl 在 300ms 内进 LOST（用上一帧 turn 惯性滑），
     *   3 秒后进 STOPPED 并刹停，测试直接中断。 */
    ctrl_set_error(0.0f, 1);

    /* 兜底：把控制层拉回 RUN。
     *
     * ctrl_start() 只在 IDLE/STOPPED 生效，卡在 LOST 时会被忽略。
     * 而 ctrl_tick() 里 START 的判定在 STOP 之前，同一周期同时发
     * stop+start 的结果是先进 RUN 又被 STOP 打回 IDLE。
     *
     * 所以卡在 LOST 时分两圈走：
     *   本圈：ctrl_stop()  -> 下一个中断落回 IDLE
     *   下圈：ctrl_start() -> IDLE 变 RUN
     * angle_wait_start 就是这两圈之间的标记。 */
    {
        ctrl_state_enum st = ctrl_get_state();

        if ((CTRL_STATE_RUN != st) && (CTRL_STATE_LOST != st))
        {
            /* IDLE / STOPPED：可以直接起 */
            if (!island_test_active())
            {
                island_test_enter(angle_val[ANGLE_IDX_TGT]);
            }
            ctrl_start();
            angle_wait_start = 0;
        }
        else if (CTRL_STATE_LOST == st)
        {
            if (angle_wait_start)
            {
                /* 上圈已经 stop 过，这圈应该已经不在 LOST 了；
                 * 还在就再等一圈，不要重复发 stop 把自己锁死 */
                angle_wait_start = 0;
            }
            else
            {
                ctrl_stop();
                angle_wait_start = 1;
            }
        }
    }

    /* 参数一直保持同步，运行中改 KI/KD 立即生效 */
    angle_push_param();

    /* ---- 定时刷新显示 ---- */
    if ((ui_tick_get() - angle_last_ms) >= ANGLE_REFRESH_MS)
    {
        angle_last_ms = ui_tick_get();
        angle_draw_status();
    }
}

void task_angle_leave(void)
{
    angle_running = 0;
    island_test_exit();
    ctrl_stop();
}
