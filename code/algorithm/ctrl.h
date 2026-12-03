#ifndef _CTRL_H_
#define _CTRL_H_

#include "zf_common_headfile.h"
#include "tune.h"

/*
 * 循迹控制层
 *
 * 职责: 把视觉给的一维误差 err 变成左右轮的目标转速
 *
 * ---------------------------------------------------------------
 * 串级结构
 *
 *   视觉 err  -->  [转向环 位置式P]  -->  turn (差速 RPM)
 *                                            |
 *                          base(巡航速度) +/- turn
 *                                            |
 *                                            v
 *                              [左右轮速度环 增量式PID]  --> 占空比
 *                                            |
 *                                            v
 *                                        8701 -> 电机
 *
 * 转向环是外环, 速度环是内环. 速度环在 chassis 里, 本模块只到"目标 RPM".
 * ---------------------------------------------------------------
 *
 * 符号约定 (非常重要, 接反了车会往反方向打)
 *
 *   err > 0  线在画面右侧  -->  车应该右转
 *   右转 = 左轮快、右轮慢  (左轮在车体左侧, 转得快就会把车头往右推)
 *   所以: left = base - turn, right = base + turn
 *   要满足 err > 0 时 turn < 0, 即 turn 与 err 反号
 *
 *   本模块用标准写法 PID_Calc(target=0, feedback=err):
 *     内部 e = 0 - err = -err
 *     err > 0 -> e < 0 -> turn < 0 -> left 变大 -> 右转  正确
 *
 *   改这段之前先画一遍: 左轮快=车头向右. 这是差速车最反直觉的一点.
 * ---------------------------------------------------------------
 *
 * 目前视觉还没移植过来
 *
 *   ctrl_tick() 读的是 ctrl_set_error() 写进来的值.
 *   暂时没有视觉时, 该值恒为 0, 行为就是"两轮同速直行".
 *   等 vision.c 写好, 在 task_track_run() 里把 g_vis.err 喂进
 *   ctrl_set_error() 即可, 本文件不用改.
 * ---------------------------------------------------------------
 */

/* ==================== 可调参数 ==================== */

/* ==================== 巡航速度 ====================
 *
 * 这两个值已经挪到 tune 模块：TRACK 页可调，Flash 保存。
 *   当前生效 = g_tune[TUNE_CRUISE]
 *   上电初值 = g_tune_def[TUNE_CRUISE]（第一次上电 = 出厂值）
 *
 * 下面只留范围上下限，供 ctrl_set_cruise() 做保护性钳位。
 * 出厂值本体在 tune.c 的 g_tune_items[] 里，只有那一份。
 */
#define CTRL_CRUISE_MIN         (600.0f)
#define CTRL_CRUISE_MAX         (4000.0f)

/* 内轮死区 (RPM)  -- 实测值
 * 低于这个转速电机不转. 用于 base 的下限计算, 不用于差速限制
 * (差速限制见 CTRL_INNER_WHEEL_MIN_RPM). */
#define CTRL_WHEEL_MIN_RPM      (520.0f)

/* 最小差速预算 (RPM)
 * base 的下限 = WHEEL_MIN + TURN_MIN. 防止元素降速把 base 压到
 * 电机都带不动、或者转向空间全被吃掉. */
#define CTRL_TURN_MIN_RPM       (160.0f)

/* 转向时内轮的最低转速 (RPM)  -- 决定最小转弯半径
 *   0 = 允许内轮完全停转 (推荐, 直角弯需要)
 * 转弯半径 R = 轮距 x base / (2 x turn), turn 上限 = base - 这个值.
 *
 * 2026-11-19 实车: 设成 250 时直角弯过不去. base=680 时 turn 上限只剩
 * 430, R = 0.79 x 轮距, 内轮一直 >=250 把车往前推, 永远绕不进弯.
 * 改回 0: turn 上限 = 680, 内轮可停, R = 0.50 x 轮距.
 * 实测两轮 1500 RPM 都跟得住(MOTOR 页), 转向权限不该被这里卡死. */
#define CTRL_INNER_WHEEL_MIN_RPM    (0.0f)

/* ==================== 转向 P（tune 模块） ====================
 *
 * 当前生效值来自 tune：
 *   CTRL_TURN_KP_LO  ->  g_tune[TUNE_KP_LO]   屏幕显示 KP_LN（直线 P）
 *   CTRL_TURN_KP_HI  ->  g_tune[TUNE_KP_HI]   屏幕显示 KP_CR（弯道 P）
 *
 * 分段插值的理由见 ctrl.c 的 ctrl_turn_kp() 注释。
 * ERR_LO / ERR_HI 是插值过渡区，调整频率极低，仍保留为宏。
 *
 * KI / KD 恒为 0：
 *   视觉 err 已经有斜率项（CFG_ERR_SLOPE_W）提供"预判"，
 *   再加 D 相当于二次求导，直线噪声会被剧烈放大。
 */
#define CTRL_TURN_KP_INIT       (2.5f)      /* 仅 PID_Init 的占位值 */

/* 分段插值的过渡区（err 单位 = 像素）
 * |err| < ERR_LO   全用 KP_LN
 * |err| > ERR_HI   全用 KP_CR
 * 中间线性插值。这两个值是"结构参数"，不在屏上调。 */
#define CTRL_TURN_ERR_LO        (8.0f)
#define CTRL_TURN_ERR_HI        (60.0f)
/* ---- 大误差帧级微分阻尼（TRACK 页 KD_CR）----
 *
 * 为什么把 Kd 放在这里而不打开 PID_Calc:
 *   ctrl_tick 250Hz, 视觉 50Hz。直接填 Kd 会让 5 拍里 4 拍微分=0
 *   1 拍微分=整帧差，变成脉冲。这里按找相邻帧差算，
 *   再在 5 拍里保持不变。
 *
 * 门控用 max(|err|,|d_err|) 而不是只看 |err|:
 *   回正穿越 12px 区时 |err| 小但 |d_err| 大,
 *   只看 |err| 会在最需要阻尼的时候把 Kd 关掉。
 */
#define CTRL_KD_GATE_LO         (5.0f)   /* 门控下沿 (px), 之下逐渐开 */
#define CTRL_KD_GATE_HI         (12.0f)  /* 门控上沿 (px), 之上全开 */
#define CTRL_KD_DERR_MAX        (25.0f)  /* 帧差限幅 (px), 防丢线恢复/切边冲击 */

/* 转向输出上限（RPM）  -->  tune 的 TUNE_TURN_MAX（屏幕 TMAX）
 *
 * 实际生效的是 turn_lim = min(base - INNER_WHEEL_MIN, TUNE_TURN_MAX)。
 * 弯道半径不够就加大 TMAX；直线不需要它（直线靠 KP_LN 压低）。
 */

/* 转向死区 (err 单位)
 * 视觉 err 有 1~2px 抖动, 死区取 2.5 避免直道上无意义的来回修正 */
#define CTRL_TURN_DEAD_ZONE     (1.5f)   /* 2026-11-24: 2.5->1.5，小偏差也要修 */

/* 转向环积分限幅
 * Ki=0 时不影响输出, 但 PID_Calc 内部仍累加 err_sum.
 * 限幅防止以后开 I 时积分饱和. */
#define CTRL_TURN_INT_MAX       (50.0f)

/* 弯道减速下限  -->  tune 的 TUNE_CURVE_SLOW（屏幕 SLOW）
 *
 * 存储值是 50~100（整数，代表 0.50~1.00），tune_get() 自动除以 100。
 * 弯道冲出去就调小；弯道速度不够就调大。
 */
#define CTRL_CURVE_ERR_SPAN     (80.0f)

/* 丢线保护: 三阶段
 *   阶段 1  HOLD     0 ~ 300ms    保持上一拍转向, 速度 x0.75
 *   阶段 2  RECOVER  300 ~ 600ms  转向回正, 速度 x0.75
 *   阶段 3  STOP     600ms+       刹停
 *
 * 为什么要阶段 1: 视觉 50fps, 单帧丢线很常见(反光/阴影).
 * 一丢线就回正会让方向盘抽一下; 保持上一拍转向最稳.
 *
 * 2026-11-19 实车: HOLD 只有 100ms 太短 —— 直角弯里线一断, 100ms 后
 * RECOVER 就 turn=0 强制回正, 等于弯道中途主动放弃转向(正是"弯不过去"
 * 的第二种成因). 加长到 300ms, 让车带着弯道转向撑过短暂断线.
 *
 * STOP 1500ms 太长: 按 800RPM 估算要直行 1.4s / 近半米才刹车, 丢线时
 * 车会一路冲出赛道. 收回 600ms.
 *
 * 2026-11-19 直线抽搐根因:
 *   单帧丢线 -> base = 800 x 0.75 = 600 -> 被 base_floor(680) 抬回 680
 *   -> 恢复后回到 800, 左右轮目标两拍内跳 120 RPM.
 *   增量式速度环 Kp=18.2 => 单拍占空比变化 18.2 x 120 ~ 2184/3000,
 *   电机猛抽一下, 发生时刻由视觉随机丢帧决定, 所以"走着走着抽一下".
 *
 *   解法: 丢线时不再降速(SLOW 系数置 1.0), 目标连续, 阶跃消失.
 *   安全保护仍然在: 600ms 后照常刹停.
 *
 * HOLD 阶段不调 PID_Calc: 视觉丢线时 err 是旧值且不变,
 * 反复喂同一个 err 会让积分持续累加(windup). */
#define CTRL_LOST_HOLD_MS       (300)
#define CTRL_LOST_HOLD_SLOW     (1.0f)
#define CTRL_LOST_STOP_MS       (600)
#define CTRL_LOST_SLOW_RATIO    (1.0f)

/* 起步斜坡 (ms)
 * 直接给满速目标会让车"蹭"一下窜出去. 从死区速度爬到目标速度. */
#define CTRL_RAMP_MS            (300)

/* 控制周期, 必须和 chassis 的 CHASSIS_PERIOD_MS 一致
 * (hw_encoder.h 里 ENC_SAMPLE_MS = 20) */
#define CTRL_PERIOD_MS          (4)   /* 2026-11-24: 20->4，TIM7 实际 4ms 中断，原来写 20 导致丢线保护快5倍 */

/* ==================== 运行状态 ==================== */

typedef enum
{
    CTRL_STATE_IDLE = 0,        //未启动, 底盘保持停车
    CTRL_STATE_RUN,             //正常循迹
    CTRL_STATE_LOST,            //丢线降速中
    CTRL_STATE_STOPPED,         //丢线超时, 已刹车
}ctrl_state_enum;

/* ==================== 接口 ==================== */

//初始化: 建 PID + 清状态. 必须在 chassis_init 之后调用
void ctrl_init(void);

/*
 * 喂入本帧视觉误差. 主循环里调用, 频率约等于视觉帧率.
 * 内部只存值, 不做控制计算.
 *   参数 err: 视觉的 g_vis.err. 负=线偏左, 正=线偏右
 *   参数 valid: 1=本帧视觉可信, 0=不可信(丢线/置信度低)
 */
void ctrl_set_error(float err, uint8 valid);

/* ---- 前馈通道（2026-12-03，与 err 解耦）----
 *
 * 原来近处斜率和折角偏置都在 vision_track.c 里直接 err += ...，
 * 二者与位置误差共用同一个 Kp 和 ERR_LP 低通，量纲不同、无法单独调、
 * 也无法单独做速度调度。现在拆成独立入口：
 *
 *   slope  近处中心线斜率（px/row，已过 gate），turn += SLOPE_W * slope
 *          正值 = 线往右延伸 = 车头偏左 = 需要右打方向
 *   corner 折角方向 -1/0/+1，turn += BIAS * corner
 *
 * 两者都只是"写入"，下一次 ctrl_tick 生效。Vision 不再往 err 里塞。
 */
/* 曲率前馈的等效探针距离（行）。kappa 乘 0.5*L^2 换成
 * "前瞻 L 行处的横向偏移 px"，只影响 FF_KAP 的标度。 */
#define CTRL_FF_ROW_PROBE       (30)

/* 曲率前馈的直道关断门控（单位 px/row^2，与 g_steer_curv 同量纲）
 *
 * 直线段二阶差分理论上恒为 0，但像素量化噪声会被放大，
 * 不加门控会在直道上产生假推力。低于 LO 完全不输出，
 * 高于 HI 全量输出，中间线性过渡避免硬切换。
 *
 * span=14 时噪声的 sigma 约 0.007~0.014（像素量化 0.5px 传导），
 * 急弯曲率实测在 0.03 以上，所以 LO=0.010 挡噪声、HI=0.020 全量放行。
 */
#define CTRL_FF_CURV_LO         (0.010f)
#define CTRL_FF_CURV_HI         (0.020f)

void ctrl_set_feedforward(float slope, float corner, float curv);

/* 当前生效的前馈分量（RPM），遥测/调试用 */
float ctrl_get_ff(void);

/* ---- 陀螺仪角速度阻尼（2026-12-03）----
 *
 * 视觉反馈有 20~60ms 延迟，等 err 回落时车往往已经转过头。
 * 陀螺仪测的角速度是零延迟的，可以在"转够了"的瞬间立刻收力。
 *
 * 和 KD_CR 的区别：
 *   KD_CR 用 err 的帧间差分，间接反映角速度，有延迟且被 ±25 钳位
 *   这里直接用陀螺仪的 z 轴角速度，零延迟、无钳位
 *
 * 单位：dps（度/秒）。直角时车身角速度约 200~400 dps。
 * 量级：KD_YAW=1.0 时，300dps 产生 300 RPM 的阻尼。
 *
 * 符号：取决于 IMU 安装方向，可能是反的。填负数即可。
 *       先在小角度试，符号反了会变成正反馈（车会越摆越大）。
 */
/* 陀螺仪阻尼的输入低通系数（0~1）
 * 45fps 视觉 + 3200RPM 时原始 gyro 噪声约 ±5dps。
 * 0.35 对应约 1 帧（20ms）时间常数，比视觉的 2~3 帧快。 */
#define CTRL_GYRO_LP_ALPHA      (0.35f)

/* 陀螺仪掉线判定：连续多少拍没收到新数据就清零输入。
 * ctrl_tick 250Hz，25 拍 = 100ms，视觉 45fps 的 4~5 帧。 */
#define CTRL_GYRO_LOST_TICKS    (25)

void  ctrl_set_gyro_rate(float dps_z);   /* 由 task_track 每帧喂入 */
float ctrl_get_gyro_rate(void);          /* 当前滤波后的值，遥测用 */

/* 阻尼开关（只影响 TRACK 页 通过 KD_CR 这条通道，
 * 不影响战位器时的正常循线）
 *   enable = 1  阻尼生效
 *   enable = 0  阻尼被屏蔽，行为同 KD_CR=0
 * 用于环岛/出岛期间屏蔽，保证环岛动作一字不变。 */
void ctrl_set_damp_mask(uint8 enable);

/* VOFA 调参用的 err 注入。
 * on=1：此后视觉帧被忽略，控制环拿 err 当输入（有效性恒为 1）；
 * on=0：退出注入，下一帧视觉结果接管。
 * 典型用法：START 起转稳速，E=30 看转向，E=0 看回正，
 *           一路用 T= 调 KP/KD 直到回正快且不超调。 */
void ctrl_set_err_override(uint8 on, float err);

//当前是否处于 err 注入（1=是）
uint8 ctrl_err_override_active(void);

/* 闭环调参模式：固件里跑一台虚拟小车，err 由虚拟横移和车头角算出来，
 * 会随控制动作自己回 0。用来在桌面上评估超调/稳定时间。
 *   on=1 开启，base_err 是初始扰动（和 E= 的含义一样，px）
 *   on=0 关闭，交还视觉 */
void  ctrl_set_sim(uint8 on, float base_err);

//当前是否处于闭环调参模式
uint8 ctrl_sim_active(void);

//闭环模式当前虚拟 err（开环/视觉模式下无意义）
float ctrl_sim_err(void);

/* The vision/control bridge selects this exit-only speed profile. */
enum {
    CTRL_EXIT_OFF = 0,
    CTRL_EXIT_TRACK,
    CTRL_EXIT_HOLD,
    CTRL_EXIT_LOST
};
#define CTRL_EXIT_TRACK_SCALE        (0.80f)
#define CTRL_EXIT_HOLD_SCALE         (0.65f)
#define CTRL_EXIT_LOST_SCALE         (0.60f)
#define CTRL_EXIT_SCALE_DOWN         (0.010f)
#define CTRL_EXIT_SCALE_UP           (0.002f)
#define CTRL_EXIT_LOST_TURN_DECAY    (0.995f)
void ctrl_set_exit_phase(uint8 phase);
/* Ordinary-corner-only request. 100 disables; exit profiles retain priority. */
void ctrl_set_corner_speed(uint8 percent);

//启动循迹 (软启动斜坡生效). 置启动请求, 下一控制拍在 TIM7 里生效
void ctrl_start(void);

/*
 * 在线改巡航速度 (RPM)
 * 运行中也可以改, 下一控制周期生效.
 * 传进来的值会被夹在 [CTRL_CRUISE_MIN, CTRL_CRUISE_MAX] 内.
 */
void ctrl_set_cruise(float rpm);

//当前巡航速度 (RPM)
float ctrl_get_cruise(void);

/*
 * 速度提示系数 (0.0 ~ 1.0), 乘在巡航速度上
 *
 * 用途: 视觉判定环岛 / 岔路时压速度, 但控制层不需要知道"为什么".
 *       这样 ctrl.c 不依赖 vision.h, 换视觉算法不用改控制代码.
 *
 *   1.0 = 不额外减速 (默认)
 *   0.6 = 环岛
 *   0.7 = 岔路
 *
 * 每个控制拍生效, 不调用则保持上次的值. ctrl_start() 时复位为 1.0.
 */

/* 停止: 置停车请求, 下一控制拍(<=20ms)在 TIM7 里执行刹车并回到 IDLE.
 * 不在调用处直接刹车, 避免和正在跑的 chassis_tick 抢电机/PID 状态. */
void ctrl_stop(void);

/*
 * 控制步进. 每 CTRL_PERIOD_MS 调一次.
 *
 * 调用方式: 在 TIM7 中断里调用, 且必须排在 chassis_tick() 之前
 * (见 isr.c). 同一拍内: ctrl_tick 先算出新目标并下发, chassis_tick
 * 再用新目标跑速度环, 目标生效延迟为 0.
 *
 * 为什么必须放中断: 主循环一圈 8~25ms 不等(视觉 6~9ms + 刷屏 10~13ms),
 * 用 chassis_get_tick() 轮询触发会让控制节拍随机抖动, 偶尔丢一拍。
 * ctrl_tick 只有几十条浮点运算(<50us), 对 TIM7 无负担。
 */
void ctrl_tick(void);

//当前状态
ctrl_state_enum ctrl_get_state(void);

//上一周期的实际输出, 给屏显用
void ctrl_get_output(float *left_rpm, float *right_rpm, float *turn);

//本拍转向分量 (RPM), 便于 VOFA 单通道看曲线
float ctrl_get_turn(void);

//最近一次喂进来的 err (调试用)
float ctrl_get_error(void);

//最近一次 ctrl_set_error 算出的 err 微分（Kd 的输入）
//已过 CTRL_KD_DERR_MAX 钳位，用于遥测直接观察 Kd 项。
float ctrl_get_derr(void);

#endif
