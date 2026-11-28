#ifndef _TASK_ANGLE_H_
#define _TASK_ANGLE_H_

#include "zf_common_headfile.h"
#include "hw_key.h"

/*
 * 角度环测试页
 *
 * 用途：给岛环出岛动作（yaw 角度环）调 PID。
 * 出岛角度环跑在 TIM7 4ms 中断里，本页通过 island_test_*()
 * 接口驱动同一份代码，所以这里调出来的增益可以直接搬去
 * island.h 的 ISLAND_AFTER_KP / KI / KD。
 *
 * 与 TRACK 页不同，本页不需要摄像头：误差来自 IMU 的 yaw 积分。
 * 把车架空或者放在地上按住都行，轮子会按角度环输出转。
 *
 * 按键：
 *   UP / DOWN    选参数（KP / KI / KD / BASE / TGT）
 *   S1 / MID     当前参数 -1 档 / +1 档
 *   RIGHT        开始 / 停止测试
 *   LEFT         返回菜单
 *
 * 为什么不用 S2：
 *   这块板子的 S2 按不动（按键扫描读不到，菜单 KEY DEBUG 显示 K:--），
 *   所以本页把"+1"挪到 MID，把"开始/停止"腾到 RIGHT，
 *   全部只用确认可用的五个键。
 *
 * TGT 是相对"按下 MID 那一刻车头朝向"的目标角度：
 *   0    = 保持不动，用来测抗扰动
 *   90   = 左转 90 度并锁住，用来测阶跃响应
 *   -90  = 右转 90 度
 */

#define ANGLE_REFRESH_MS    (100)

void task_angle_show(void);
void task_angle_key(key_id_enum id);
void task_angle_run(void);
void task_angle_leave(void);

#endif /* _TASK_ANGLE_H_ */
