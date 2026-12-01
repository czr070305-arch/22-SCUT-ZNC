#include "ctrl.h"
#include "pid.h"
#include "chassis.h"

/*
 * 符号约定速查 (改代码前先看 ctrl.h 顶部那段)
 *
 *   err > 0 (线在右) -> 需要右转 -> 左轮快右轮慢
 *   本文件用 PID_Calc(target=0, feedback=err), 内部 e = -err
 *   所以 err > 0 时 turn < 0, 而 left = base - turn 就会变大
 */

//转向环: 位置式, 输出是差速量(RPM)
static PID_t ctrl_turn_pid;

/* ---- 主循环 <-> TIM7 共享数据 ----
 *
 * 从本版起 ctrl_tick() 在 TIM7 中断里跑(和速度环同一拍), 下面这些变量
 * 一部分由主循环写(命令/输入), 一部分由中断写(状态/输出), 必须标 volatile,
 * 防止编译器把"只在中断里被改"的变量当死代码优化掉。
 *
 * 原子性说明:
 *   - 单精度 float 在 RV32 上是对齐 32 位单次读写, 硬件层面原子, 无需加锁
 *   - 成对字段(err + valid)用临界区保护, 防止中断读到"新 err + 旧 valid"
 *   - 启动/停车请求用位标志: 主循环只置位, 真正的状态切换留给中断做,
 *     避免主循环在 PID 计算中途改 PID 历史 / 底盘状态
 */
#define CTRL_REQ_START          (1u << 0)
#define CTRL_REQ_STOP           (1u << 1)
static volatile uint8 ctrl_req = 0;

//当前巡航速度(RPM), 可由页面在线改
static volatile float ctrl_cruise   = 800.0f;      /* 占位，ctrl_init 从 tune 取 */

//最近一次视觉给的误差, 以及它是否可信
static volatile float ctrl_err      = 0.0f;
static volatile uint8 ctrl_err_valid = 0;
static volatile uint8 ctrl_exit_phase = CTRL_EXIT_OFF;
/* Only TIM7 writes the current scale. Main code publishes the requested phase. */
static float ctrl_exit_scale = 1.0f;
static volatile uint8 ctrl_corner_pct = 100;
static float ctrl_corner_scale = 1.0f;

/* ---- 大误差帧级微分阻尼（TRACK 页 KD_CR）----
 * s_ctrl_derr   在 ctrl_set_error() 里按视觉帧差算。
 * s_damp_enable 环岛/出岛时置 0，屏蔽阻尼。 */
static volatile float s_ctrl_derr = 0.0f;
static volatile uint8 s_have_last_err = 0;
static volatile uint8 s_damp_enable = 1;

/* VOFA err 注入（调参用，不需要真车跑）
 * E=<err> 开启后 ctrl_set_error() 忽略视觉输入、有效性强制为 1，
 * ctrl_err 就是这里的值。E=0 相当于一次阶跃：err 从旧值直接跳 0，
 * s_ctrl_derr 照常算出跳变差，Kd 阻尼也能一起观察。
 * 注意：注入时不会走视觉的 ERR_LP 低通，是纯阶跃。
 * d_err 由 ctrl_set_err_override() 自己算：注入期间 ctrl_set_error
 * 短路不更新 ctrl_err，走视觉那条路差分永远是 0。 */
static volatile float s_err_override = 0.0f;
static volatile uint8 s_err_override_on = 0;

/* ---- 闭环调参模式（S=<err>） ----
 * 和开环注入的区别：开环 E=xx 时 err 恒为 xx，车原地转圈；
 * 闭环 S=xx 时固件里跑一台虚拟小车，err 由两个虚拟状态算出来：
 *   横向偏移 vx，车头偏角 vth
 * 每 20ms 更新一次，和真实视觉帧率一致。改参数就能看到
 * "err 冲回 0 的过程"，桌面上就能评估超调和稳定时间。
 *
 * 为什么需要：真车闭环必须有真图像，桌面没有。虚拟小车里
 * 误差到轮速的关系是纯运动学，参数固定，所以是"在电脑上跑"——
 * 唯一没被验证的是车体惯性，但趋势和参数相对关系是对的。 */
static volatile uint8 s_sim_on    = 0;
static volatile float s_sim_vx    = 0.0f;   /* 虚拟横移 cm, 右正 */
static volatile float s_sim_vth   = 0.0f;   /* 虚拟车头 deg, 右正 */
static volatile uint8 s_sim_sub   = 0;      /* 20ms 分频计数 */
static volatile float s_sim_err   = 0.0f;   /* 当前虚拟 err, 遥测用 */
static volatile float s_sim_derr  = 0.0f;
static volatile float s_sim_prev  = 0.0f;
static volatile float s_sim_base  = 0.0f;   /* 初始扰动，整个仿真期间不变 */

//运行状态
static volatile ctrl_state_enum ctrl_state = CTRL_STATE_IDLE;

//速度提示系数: 视觉判环岛/岔路时压速度, 1.0 = 不减速

//丢线累计时间(ms)
static uint32 ctrl_lost_ms = 0;

//软启动已运行时间(ms), 到 CTRL_RAMP_MS 为止
static uint32 ctrl_ramp_ms = 0;

//上一周期的输出(中断写, 主循环屏显读)
static volatile float ctrl_out_left  = 0.0f;
static volatile float ctrl_out_right = 0.0f;
static volatile float ctrl_out_turn  = 0.0f;

//初始化
void ctrl_init(void)
{
    //位置式 + 输出限幅 + 积分限幅 + 死区
    //
    //int_max 必须给一个有限值, 不能给 0(0=不限幅).
    //原因: PID_Calc 里 err_sum 是无条件累加的, 现在 Ki=0 所以不影响输出,
    //      但将来为了消除直道偏置打开 Ki 时, err_sum 已经累到几十万,
    //      一启 I 项就会瞬间打出一个巨大的转向量, 车会直接甩出去.
    //      提前限住, 以后开 I 才安全.
    PID_Init(&ctrl_turn_pid,
             CTRL_TURN_KP_INIT, 0.0f, 0.0f,
             (float)g_tune[TUNE_TURN_MAX], CTRL_TURN_INT_MAX, CTRL_TURN_DEAD_ZONE,
             PID_MODE_POS);

    ctrl_corner_pct = 100;
    ctrl_corner_scale = 1.0f;
    ctrl_req        = 0;
    ctrl_cruise     = tune_get(TUNE_CRUISE);
    ctrl_err        = 0.0f;
    ctrl_err_valid  = 0;
    ctrl_state      = CTRL_STATE_IDLE;
    ctrl_lost_ms    = 0;
    ctrl_ramp_ms    = 0;
    ctrl_out_left   = 0.0f;
    ctrl_out_right  = 0.0f;
    ctrl_out_turn   = 0.0f;
    ctrl_exit_phase = CTRL_EXIT_OFF;
    ctrl_exit_scale = 1.0f;
}

//喂入视觉误差
void ctrl_set_exit_phase(uint8 phase)
{
    if (phase > CTRL_EXIT_LOST) { phase = CTRL_EXIT_OFF; }
    ctrl_exit_phase = phase;
}

/* 阻尼开关：环岛/出岛期间置 0，让 Kd 这条通道完全不起作用。
 * 这样环岛动作就和加 Kd 之前一字不变。 */
void ctrl_set_damp_mask(uint8 enable)
{
    s_damp_enable = (enable != 0) ? 1 : 0;
}

void ctrl_set_error(float err, uint8 valid)
{
    /* 注入时视觉帧直接丢掉。但要把 ctrl_err_valid 拉成 1：
     * 车可能根本没上赛道（桌面测参数），视觉一帧都进不来，
     * valid 若一直是 0，ctrl_tick 会卡在丢线 HOLD 分支，
     * 注入值永远走不到 PID。valid 拉 1 后走的是正常控制循环。 */
    if(s_err_override_on != 0)
    {
        /* 只在从 0 变 1 那一刻写，避免每帧抢中断里的状态。 */
        if(ctrl_err_valid == 0)
        {
            uint32 primask = interrupt_global_disable();
            ctrl_err_valid = 1;
            interrupt_global_enable(primask);
        }
        return;
    }

    /* NaN / Inf 兜底. 视觉侧已经清洗过, 这里再挡一次:
     * NaN 与任何数比较都为 false, 会绕过 ctrl_tick 里所有限幅,
     * 直接传进 PID_Calc -> chassis_set_target -> 电机乱转.
     * 一旦收到脏值就当作"本帧无效", 让丢线保护接管. */
    if(!(err == err))
    {
        uint32 primask = interrupt_global_disable();
        ctrl_err_valid = 0;
        interrupt_global_enable(primask);
        return;                     /* 保留上次的 ctrl_err 不动 */
    }
    if(err >  1.0e6f) err =  1.0e6f;
    if(err < -1.0e6f) err = -1.0e6f;

    /* err 和 valid 必须成对更新: 中断随时可能打断这里,
     * 若写到一半(新 err + 旧 valid)被中断取走, 会多算一拍错误输入。
     * 关中断只有几条指令, 50Hz 调用下代价可忽略。 */
    {
        uint32 primask = interrupt_global_disable();
        /* 帧差必须在赋新 ctrl_err 之前算:
         * 此刻 ctrl_err 还是上一视觉的值，相减正好是 20ms 帧差。
         * 丢线 / 首帧不连续时置 0，避免跨断挡算出虚假帧差。 */
        if (valid && s_have_last_err) {
            float d = err - ctrl_err;
            if (d >  CTRL_KD_DERR_MAX) d =  CTRL_KD_DERR_MAX;
            if (d < -CTRL_KD_DERR_MAX) d = -CTRL_KD_DERR_MAX;
            s_ctrl_derr = d;
        } else {
            s_ctrl_derr = 0.0f;
        }
        s_have_last_err = valid;

        ctrl_err       = err;
        ctrl_err_valid = valid;
        interrupt_global_enable(primask);
    }
}

//==================== 闭环调参：虚拟小车 ====================

/* 一圈虚拟小车。和真实赛道的差别只有：没有图像、没有惯性。
 * 这一段的误差到轮速关系是纯运动学，和真车一致。
 *
 * 每拍做三件事：
 *   1. 虚拟横向位置和车头角按上一拍的轮速积分
 *   2. 用它们算出这一拍的 err
 *   3. 算出该给的 derr
 * 车速换算用 SPEED_REF 当参考：Speed 越多快，几何上等效
 * 于"车跑得更快"，但横移量是按轮速差算的，所以速度高低
 * 不影响回正过程本身，只影响横向漂移比例。 */

#define SIM_LAT_K      (2.7f)   /* 横移 1cm -> err 变化多少 px */
#define SIM_HEAD_K     (1.5f)   /* 车头偏 1 度 -> err 变化多少 px */
#define SIM_WHEELBASE  (24.0f)  /* 轮距 cm */
#define SIM_ERR_CLAMP  (110.0f) /* 视觉侧 err 硬限幅，和 vision 一致 */
#define SIM_DERR_CLAMP (25.0f)  /* 等于 ctrl_set_error 里的帧差限幅 */

static void sim_step(float dt_s)
{
    float vcm;          /* 两轮平均线速度 cm/s */
    float wdeg;         /* 角速度 deg/s */
    float e;
    float dd;

    /* 符号约定（依据 hw_encoder.h:53 "小车前进时 get_speed() 返回正数"）：
     *   两轮正 = 前进
     *   左轮快右轮慢 = 车右转。定义 vth > 0 为右转，则 vth_dot ∝ (L - R)
     *   vx > 0 为车向右偏
     *
     * 视觉关系：车右转或右偏，画面里的线都会相对往左走，err 减小。
     *   所以 err = err0 - LAT*vx - HEAD*vth
     * （写成加号会是正反馈，err 一路冲到限幅，车原地打转）
     *
     * 比例系数 0.0909 把 RPM 换成 cm/s，只决定"虚拟小车跑多快"，
     * 不参与物理结论。Speed=2200 时约 200cm/s。 */
    vcm  = (ctrl_out_left + ctrl_out_right) * 0.5f * 0.0909f;
    wdeg = (ctrl_out_left - ctrl_out_right) * 0.0909f / SIM_WHEELBASE * 57.29578f;

    s_sim_vth += wdeg * dt_s;
    s_sim_vx  += vcm * (s_sim_vth * 0.0174533f) * dt_s;

    /* 基准用 s_sim_base（设置时定死），不能用 s_err_override——
     * 它下面会被写成 e，下一拍再拿它当基准就成了自反馈。 */
    e = s_sim_base - SIM_LAT_K * s_sim_vx - SIM_HEAD_K * s_sim_vth;
    if(e >  SIM_ERR_CLAMP) e =  SIM_ERR_CLAMP;
    if(e < -SIM_ERR_CLAMP) e = -SIM_ERR_CLAMP;

    dd = e - s_sim_prev;
    if(dd >  SIM_DERR_CLAMP) dd =  SIM_DERR_CLAMP;
    if(dd < -SIM_DERR_CLAMP) dd = -SIM_DERR_CLAMP;
    s_sim_prev = e;

    s_sim_err  = e;
    s_sim_derr = dd;
    s_err_override = e;
    s_ctrl_derr    = dd;
}

/* 开关闭环模式。on=1 时用 base 当初始扰动（err 起点），
 * 虚拟状态全部归零重新开始。 */
void ctrl_set_sim(uint8 on, float base_err)
{
    if(!(base_err == base_err)) base_err = 0.0f;
    if(base_err >  110.0f) base_err =  110.0f;
    if(base_err < -110.0f) base_err = -110.0f;

    /* 直接把 valid 拉 1 并清丢线计时。
     * 不能指望 ctrl_set_error() 去置位——它只由 Track 页面的
     * 主循环调用，桌面上不在那个页面，valid 会一直是 0，
     * ctrl_tick 卡在丢线 HOLD 分支，虚拟小车根本推不动。 */
    {
        uint32 primask = interrupt_global_disable();
        ctrl_err_valid = 1;
        ctrl_lost_ms   = 0;
        interrupt_global_enable(primask);
    }

    s_sim_on       = (on != 0) ? 1 : 0;
    s_sim_base     = base_err;
    s_err_override = base_err;
    s_sim_vx     = 0.0f;
    s_sim_vth    = 0.0f;
    s_sim_sub    = 0;
    s_sim_err    = base_err;
    s_sim_derr   = 0.0f;
    s_sim_prev   = base_err;
    s_ctrl_derr  = 0.0f;
    s_err_override_on = 1;
    if(0 == s_sim_on)
    {
        /* 退出时把 valid 交还视觉，否则会一直以为有线。 */
        uint32 primask = interrupt_global_disable();
        s_err_override_on = 0;
        ctrl_err_valid    = 0;
        interrupt_global_enable(primask);
    }
}

uint8 ctrl_sim_active(void)
{
    return s_sim_on;
}

float ctrl_sim_err(void)
{
    return s_sim_err;
}

//==================== 开环 err 注入 ====================

/* VOFA err 注入开关。on=1 开启（err 取传入值），on=0 退出注入，
 * 下一帧视觉结果接管。开的时候顺便把 err 写进去，
 * 免得下发 E=xx 之后还要等一次视觉周期。 */
void ctrl_set_err_override(uint8 on, float err)
{
    if(!(err == err)) err = 0.0f;
    if(err >  2000.0f) err =  2000.0f;
    if(err < -2000.0f) err = -2000.0f;
    if(on)
    {
        uint32 primask = interrupt_global_disable();
        float  prev;
        float  dd;

        /* 帧差在这里算：上一个是注入值，不是视觉值。
         * ctrl_set_error 注入期间短路，ctrl_err 不更新，
         * 走那条路算出来的永远是 0，Kd 脉冲会错一帧。
         * 首次开启时 prev 归零，第一次 E= 当成从 0 起的阶跃。 */
        prev = (s_err_override_on != 0) ? s_err_override : 0.0f;
        dd   = err - prev;

        if(dd >  CTRL_KD_DERR_MAX) dd =  CTRL_KD_DERR_MAX;
        if(dd < -CTRL_KD_DERR_MAX) dd = -CTRL_KD_DERR_MAX;

        s_err_override    = err;
        s_ctrl_derr       = dd;
        s_err_override_on = 1;
        /* 同 ctrl_set_sim：不依赖 Track 页面把 valid 拉起来。 */
        ctrl_err_valid    = 1;
        ctrl_lost_ms      = 0;
        interrupt_global_enable(primask);
    }
    else
    {
        uint32 primask = interrupt_global_disable();
        s_err_override_on = 0;
        ctrl_err_valid    = 0;
        interrupt_global_enable(primask);
    }
}

uint8 ctrl_err_override_active(void)
{
    return (uint8)((s_err_override_on || s_sim_on) ? 1 : 0);
}

void ctrl_set_corner_speed(uint8 percent)
{
    if(percent < 65)percent = 65;
    if(percent > 100)percent = 100;
    ctrl_corner_pct = percent;
}

void ctrl_set_cruise(float rpm)
{
    if(rpm < CTRL_CRUISE_MIN) rpm = CTRL_CRUISE_MIN;
    if(rpm > CTRL_CRUISE_MAX) rpm = CTRL_CRUISE_MAX;
    ctrl_cruise = rpm;
}

float ctrl_get_cruise(void)
{
    return ctrl_cruise;
}

// 速度提示系数: 视觉判环岛/岔路时压速度, 控制层不知道原因
//启动: 只置请求标志, 真正的状态切换在 TIM7 的 ctrl_tick 里做
void ctrl_start(void)
{
    uint32 primask = interrupt_global_disable();
    ctrl_req |= CTRL_REQ_START;
    interrupt_global_enable(primask);
}

//停车: 只置请求标志, 下一拍 TIM7 里执行(刹车 + 清 PID + 回 IDLE)
//不在这里直接调 chassis_stop: 会和在跑的 chassis_tick 抢电机/PID 状态
void ctrl_stop(void)
{
    uint32 primask = interrupt_global_disable();
    ctrl_req |= CTRL_REQ_STOP;
    interrupt_global_enable(primask);
}

/*
 * 分段增益: 按 |err| 在 KP_LO 和 KP_HI 之间线性插值
 *
 * 直道小增益防抖, 弯道大增益保转向能力. 详见 ctrl.h 的说明.
 * 用线性过渡而不是硬切换, 避免 err 跨阈值时增益突跳引起一帧抖动.
 */
static float ctrl_turn_kp(float err)
{
    float a = (err < 0.0f) ? -err : err;

    /* 低增益区: 直道和微小修正 */
    if(a <= CTRL_TURN_ERR_LO)
    {
        return tune_get(TUNE_KP_LO);
    }
    /* 高增益区: 大弯和直角弯 */
    if(a >= CTRL_TURN_ERR_HI)
    {
        return tune_get(TUNE_KP_HI);
    }
    /* 过渡区: 线性插值 */
    return tune_get(TUNE_KP_LO)
         + (tune_get(TUNE_KP_HI) - tune_get(TUNE_KP_LO))
           * (a - CTRL_TURN_ERR_LO)
           / (CTRL_TURN_ERR_HI - CTRL_TURN_ERR_LO);
}

/*
 * 软启动系数: 0 -> 1 线性上升
 * 起步时如果目标直接给 500 RPM, 速度环的增量式 PID 会一次性打满占空比,
 * 车会"蹭"一下窜出去. 300ms 斜坡让加速度可控, 也顺便避免积分饱和.
 */
static float ctrl_ramp_factor(void)
{
    if(ctrl_ramp_ms >= CTRL_RAMP_MS)
    {
        return 1.0f;
    }
    return (float)ctrl_ramp_ms / (float)CTRL_RAMP_MS;
}

void ctrl_tick(void)
{
    float turn      = 0.0f;
    float base;
    float turn_lim;
    float left;
    float right;
    float exit_target = 1.0f;
    uint8 exit_phase = ctrl_exit_phase;
    uint8 exit_profile;
    uint8 corner_profile = 0;
    uint8 corner_pct = ctrl_corner_pct;

    //---- 0) 执行主循环送来的启动/停车请求 ----
    //放在状态机之前: 本拍请求启动, 本拍立刻开始算; 请求停车, 本拍直接
    //走 IDLE 分支返回。先 start 后 stop, 保证"同一拍内停车优先"。
    {
        uint8 req;

        /* 读清必须原子: 若先读后写中间被主循环置位, 新请求会被一起抹掉。
         * 关中断只有两条指令, 20ms 一次的代价可忽略。 */
        {
            uint32 primask = interrupt_global_disable();
            req = ctrl_req;
            ctrl_req = 0;
            interrupt_global_enable(primask);
        }

        if(req)
        {
            if(req & CTRL_REQ_START)
            {
                if(CTRL_STATE_IDLE == ctrl_state || CTRL_STATE_STOPPED == ctrl_state)
                {
                    //清 PID 历史, 否则上一次停车残留的积分会让起步窜一下
                    PID_Reset(&ctrl_turn_pid);
                    ctrl_lost_ms    = 0;
                    ctrl_ramp_ms    = 0;
                    ctrl_exit_scale = 1.0f;
                    ctrl_state      = CTRL_STATE_RUN;
                }
            }

            if(req & CTRL_REQ_STOP)
            {
                ctrl_state      = CTRL_STATE_IDLE;
                ctrl_lost_ms    = 0;
                ctrl_ramp_ms    = 0;
                ctrl_out_left   = 0.0f;
                ctrl_out_right  = 0.0f;
                ctrl_out_turn   = 0.0f;
                ctrl_exit_scale = 1.0f;

                //底盘一起停. 这里在 TIM7 上下文里, 不会和 chassis_tick 重入.
                chassis_stop();
            }
        }
    }

    switch(ctrl_state)
    {
        case CTRL_STATE_IDLE:
        {
            //没启动: 什么都不做, 交给底盘和菜单页
            return;
        }

        case CTRL_STATE_STOPPED:
        {
            //已经刹停, 等用户手动重启
            return;
        }

        case CTRL_STATE_RUN:
        case CTRL_STATE_LOST:
        default:
        {
            break;
        }
    }

    //---- 1) 速度规划 (丢线时也要, 所以先算) ----
    switch (exit_phase) {
    case CTRL_EXIT_TRACK: exit_target = CTRL_EXIT_TRACK_SCALE; break;
    case CTRL_EXIT_HOLD:  exit_target = CTRL_EXIT_HOLD_SCALE; break;
    case CTRL_EXIT_LOST:  exit_target = CTRL_EXIT_LOST_SCALE; break;
    default: break;
    }
    /* Do not accelerate out of an exit profile while vision is still invalid. */
    if (exit_phase == CTRL_EXIT_OFF && ctrl_exit_scale < 0.999f && !ctrl_err_valid) {
        exit_target = CTRL_EXIT_HOLD_SCALE;
    }
    if (ctrl_exit_scale > exit_target) {
        ctrl_exit_scale -= CTRL_EXIT_SCALE_DOWN;
        if (ctrl_exit_scale < exit_target) { ctrl_exit_scale = exit_target; }
    } else if (ctrl_exit_scale < exit_target) {
        ctrl_exit_scale += CTRL_EXIT_SCALE_UP;
        if (ctrl_exit_scale > exit_target) { ctrl_exit_scale = exit_target; }
    }
    exit_profile = (uint8)(exit_phase != CTRL_EXIT_OFF || ctrl_exit_scale < 0.999f);
    base = ctrl_cruise * ctrl_exit_scale;
    if (exit_profile && base < CTRL_WHEEL_MIN_RPM) { base = CTRL_WHEEL_MIN_RPM; }
    /* No change at all when the corner request is off or exit owns speed. */
    if(!exit_profile && corner_pct < 100) {
        float target = (float)corner_pct * 0.01f;
        corner_profile = 1;
        if(ctrl_corner_scale > target) {
            ctrl_corner_scale -= 0.01f;
            if(ctrl_corner_scale < target)ctrl_corner_scale = target;
        } else {
            ctrl_corner_scale += 0.004f;
            if(ctrl_corner_scale > target)ctrl_corner_scale = target;
        }
        base *= ctrl_corner_scale;
        if(base < CTRL_WHEEL_MIN_RPM)base = CTRL_WHEEL_MIN_RPM;
    } else {
        ctrl_corner_scale = 1.0f;
    }


    //---- 2) 丢线判定与转向决策 ----
    if(!ctrl_err_valid)
    {
        ctrl_lost_ms += CTRL_PERIOD_MS;

        if(ctrl_lost_ms >= CTRL_LOST_STOP_MS)
        {
            //阶段 3: 丢线太久, 刹停.
            //输出也一并清零: 否则页面会显示进 STOP 前最后一拍的目标转速,
            //看起来像电机还在转, 容易误判成"没刹住".
            //异常情况(摄像头掉了/线彻底没了)必须停, 否则车会跑飞出赛道.
            ctrl_state = CTRL_STATE_STOPPED;

            ctrl_out_left  = 0.0f;
            ctrl_out_right = 0.0f;
            ctrl_out_turn  = 0.0f;

            chassis_stop();
            return;
        }

        if(ctrl_lost_ms <= CTRL_LOST_HOLD_MS)
        {
            //阶段 1 HOLD: 短暂丢线(反光/阴影), 线大概率还在原方向.
            //直接复用上一拍的 turn, 不调 PID_Calc.
            //为什么不调: 视觉丢线时 err 是旧值且每帧不变,
            //           反复喂同一个 err 会让 err_sum 持续累加(开 I 后就是 windup),
            //           而且 Kd*(e-e_last) 恒为 0, D 项失效.
            turn = ctrl_out_turn;
            base *= CTRL_LOST_HOLD_SLOW;
        }
        else
        {
            //阶段 2 RECOVER: 100ms 还没找到, 线真的不在了.
            //回正 + 降速, 让车先直行, 同时给视觉一个重新找线的机会.
            //此时 PID 状态已无意义, 重置防止恢复时输出跳变.
            /* 保持转向惯性：前一次的转向量按 15% 衰减，
             * 而不是直接归零。拐弯中丢时扔线，有转向惯性才能找回来。 */
            /* Retain the measured exit direction while slowing; normal loss is unchanged. */
            turn = ctrl_out_turn * (exit_profile ? CTRL_EXIT_LOST_TURN_DECAY : 0.85f);
            base *= CTRL_LOST_SLOW_RATIO;

        }

        ctrl_state = CTRL_STATE_LOST;
    }
    else
    {
        //---- 正常循迹 ----
        if(CTRL_STATE_LOST == ctrl_state)
        {
            //刚从丢线恢复: PID 状态是旧的, 重置一次避免输出跳变
            PID_Reset(&ctrl_turn_pid);
        }
        ctrl_lost_ms = 0;
        ctrl_state   = CTRL_STATE_RUN;

        //起步斜坡: 从死区速度爬到目标速度, 用 CTRL_RAMP_MS 平滑过渡.
        //不从 0 开始: 低于死区的那段电机根本不转, 白占斜坡时间,
        //            真正能动的时候斜坡已经用完, 等于没做平滑.
        {
            float ramp = ctrl_ramp_factor();

            base = CTRL_WHEEL_MIN_RPM + (base - CTRL_WHEEL_MIN_RPM) * ramp;
        }
        if(ctrl_ramp_ms < CTRL_RAMP_MS)
        {
            ctrl_ramp_ms += CTRL_PERIOD_MS;
        }

        /* 闭环模式：虚拟小车按 20ms 更新，模拟视觉帧率 50Hz。
         * 控制还是 250Hz，两次视觉帧之间 err 保持不变（和真车一样），
         * 这样测出来的超调/振荡才和实车上一致。
         * CTRL_PERIOD_MS=4, 所以 5 拍 = 20ms。 */
        if(s_sim_on)
        {
            s_sim_sub ++;
            if(s_sim_sub >= 5)
            {
                s_sim_sub = 0;
                sim_step(0.020f);
            }
        }

        /* 注入时用 s_err_override 作为 err 源：分段增益和 PID 反馈都用它。
         * 否则视觉帧被拒后 ctrl_err 停在旧值，KP 会一直卡在错误档位。 */
        float fb  = s_err_override_on ? s_err_override : ctrl_err;
        float dfb = s_ctrl_derr;

        if(s_err_override_on && (0 == s_sim_on))
        {
            /* 开环注入的 d_err 只在命令到达那一帧有意义，用过就清。
             * 不清的话 Kd 项成了常值偏置，阶跃响应会被测歪。
             * 闭环模式每 20ms 都有新的 derr，不能清。 */
            s_ctrl_derr = 0.0f;
        }

        /* 分段增益: 每帧按当前 err 重新设 KP.
         * 直道 err 小 -> KP 小不放大噪声; 弯道 err 大 -> KP 大保转向. */
        PID_SetTuning(&ctrl_turn_pid, ctrl_turn_kp(fb),
                      0.0f, 0.0f);

        //标准写法: target=0, feedback=err. 内部 e = -err.
        //err > 0 -> e < 0 -> turn < 0 -> left 慢 -> 右转
        /* TMAX 直接作为 PID 输出上限，不再被 max() 抬到巡航速度。
         * 2026-12-01 修：原来 om = max(TMAX, cruise)，而 cruise 就是
         * Speed，导致 TMAX 永远被吃掉，面板上拧它没有任何效果。
         * 现在 TMAX 是真正的差速上限。TMAX > Speed 时仍被下面的
         * turn_lim 截到 base，因为内轮最低到 0，再大没有意义。 */
        ctrl_turn_pid.out_max = tune_get(TUNE_TURN_MAX);
        turn = PID_Calc(&ctrl_turn_pid, 0.0f, fb);

        /* ---- 大误差帧级微分阻尼 ----
         * 符号：位置项是 -Kp*err（PID_Calc 内部 e=-err），
         *       所以微分项必须同号取反，否则阻尼变成助力。
         *       验证: 左转回正 err 90->70, d_err=-20
         *             位置项 -Kp*70 方向仍为左，微分项 -Kd*(-20)=+ 减弱左转
         *
         * 门控按 max(|err|,|d_err|)：回正穿越 12px 区时 |err| 小
         * 但 |d_err| 大，只看 |err| 会在最需要阻尼的时候把 Kd 关掉。 */
        if (s_damp_enable) {
            float a_err = fabsf(fb);
            float b_err = fabsf(dfb);
            float g_err = (a_err > b_err) ? a_err : b_err;
            float w = 0.0f;
            if (g_err >= CTRL_KD_GATE_HI) {
                w = 1.0f;
            } else if (g_err > CTRL_KD_GATE_LO) {
                w = (g_err - CTRL_KD_GATE_LO) / (CTRL_KD_GATE_HI - CTRL_KD_GATE_LO);
            }
            if (w > 0.0f) {
                turn -= tune_get(TUNE_KD_CORNER) * w * dfb;
            }
        }

        /* ---- 内轮保底：base 至少等于 |turn| ----
         *
         * 问题：turn = Kp*err，而 base = Speed 是固定值。
         *   Speed=2200、Kp=25 时 err>=88 就 turn>=2200，
         *   内轮到 0，角速度到物理极限，再大的 err 也转不快。
         * 而图集实测直角 |err| 中位数 70.9、最大 110。
         *
         * 做法：base = max(Speed, |turn|)，保证内轮总能到 0。
         * 注意不是"整体提速"——那样 base 涨、turn 不涨，
         * 内轮反而离 0 更远，转弯半径变大，越转越转不过来。
         *
         * 用 |turn| 而不是它的倍数：倍数会让内轮 > 0，半径变大。
         * 等于 |turn| 时半径恒为 轮距/2，是这台车的物理极限。
         *
         * 代价：直角时整台车会冲刺到 4000~5000 RPM。
         * 上限由 TMAX 兜底。 */
        if((0 == exit_profile) && (0 == corner_profile))
        {
            float at = fabsf(turn);

            if(at > base)
            {
                base = at;
            }
        }
    }

    /* PID 输出兜底: KP/KI/KD 万一被 VOFA 设成异常值, 或者 err 里
     * 混进了 NaN, turn 可能就是脏的. 这里再挡一次, 保证下发给底盘的
     * 一定是有限数. */
    if(!(turn == turn))
    {
        turn = 0.0f;
    }
    if(turn >  1.0e6f) turn =  1.0e6f;
    if(turn < -1.0e6f) turn = -1.0e6f;

    /* 差速上限直接取 base（已含超转）。
     * 原来这里是 ((exit||corner) ? base : ctrl_cruise)，
     * 正常循线时用 ctrl_cruise 绕过了抬高后的 base，超转会失效。
     * base 在正常分支就等于 ctrl_cruise（未超转时），行为不变。 */
    turn_lim = base - CTRL_INNER_WHEEL_MIN_RPM;
    if(turn_lim < 0.0f)
    {
        turn_lim = 0.0f;
    }
    /* 差速上限 = min(base, TMAX)。
     * base 是内轮刚好到 0 的那一点，超过就没有物理意义（内轮不会反转），
     * 所以 TMAX > Speed 不会有额外效果。TMAX < Speed 时才会真正限制转向，
     * 这是"我想限制转弯幅度"的用法。 */
    {
        float tl = tune_get(TUNE_TURN_MAX);
        if(turn_lim > tl)
        {
            turn_lim = tl;
        }
    }
    if(turn >  turn_lim) turn =  turn_lim;
    if(turn < -turn_lim) turn = -turn_lim;

    //---- 4) 差速合成 ----
    left  = base - turn;
    right = base + turn;

    //双保险: 理论上压缩后不会低于 WHEEL_MIN, 但丢线/斜坡等分支
    //可能绕过上面的计算, 这里再挡一次
    if(left  < 0.0f) left  = 0.0f;
    if(right < 0.0f) right = 0.0f;

    ctrl_out_left  = left;
    ctrl_out_right = right;
    ctrl_out_turn  = turn;

    //---- 5) 下发 ----
    chassis_set_target((int32)left, (int32)right);
}

ctrl_state_enum ctrl_get_state(void)
{
    return ctrl_state;
}

void ctrl_get_output(float *left_rpm, float *right_rpm, float *turn)
{
    if(left_rpm)  *left_rpm  = ctrl_out_left;
    if(right_rpm) *right_rpm = ctrl_out_right;
    if(turn)      *turn      = ctrl_out_turn;
}

float ctrl_get_error(void)
{
    /* 注入时视觉不动，取值也走注入，遥测通道才对得上。 */
    if(s_sim_on) return s_sim_err;
    if(s_err_override_on) return s_err_override;
    return ctrl_err;
}

float ctrl_get_turn(void)
{
    return ctrl_out_turn;
}
