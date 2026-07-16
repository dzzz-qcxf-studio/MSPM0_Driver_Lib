/**
 * @file encoder.h
 * @brief 编码器驱动 — 测量轮子转了多少、往哪转
 *
 * 编码器是啥？
 *   装在电机上的传感器，轮子转一圈会产生固定数量的脉冲信号
 *   通过数脉冲就能知道轮子转了多少，通过两个信号的相位差能判断方向
 *
 * 接线：
 *   每个编码器有 A、B 两根信号线
 *   A 相上升沿触发中断 → 读 B 相电平判断方向
 *     A 上升时 B=高 → 正转，计数 +1
 *     A 上升时 B=低 → 反转，计数 -1
 *
 * 用法：
 *   1. Encoder_Init() 初始化
 *   2. 直接读 encoder_left_cnt / encoder_right_cnt 获取脉冲数
 *   3. 在定时中断里调用 Encoder_Update() 读取并清零
 */

#ifndef __ENCODER_H
#define __ENCODER_H

#include "ti_msp_dl_config.h"
#include <stdint.h"

/* ---- 编码器参数（根据你用的编码器型号修改） ---- */
#define ENCODER_PPR     13      /* 编码器每转一圈产生的脉冲数（霍尔编码器常见 13 或 11） */
#define GEAR_RATIO      30      /* 电机减速比（电机转 30 圈，轮子才转 1 圈） */
#define WHEEL_DIA_MM    65      /* 轮子直径（毫米），算路程用 */
#define PI_F            3.14159f /* 圆周率 */

/* 脉冲计数（volatile 表示这个变量可能被中断修改，编译器不要优化掉它）
 * 中断里写（+1 或 -1），主循环或定时中断里读 */
extern volatile int32_t encoder_left_cnt;    /* 左轮脉冲计数 */
extern volatile int32_t encoder_right_cnt;   /* 右轮脉冲计数 */

void Encoder_Init(void);       /* 初始化：使能 GPIO 中断 */
void Encoder_Update(void);     /* 在定时中断中调用：读取并清零计数 */

#endif
