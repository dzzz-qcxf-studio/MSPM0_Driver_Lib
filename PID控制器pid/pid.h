/**
 * @file pid.h
 * @brief PID 控制器 — 自动调节的"大脑"
 *
 * PID 是啥？
 *   想象你在洗澡调水温：
 *     目标温度 40°，当前 20°，差了 20° → 开大热水（P 作用）
 *     差距一直没消除 → 慢慢把热水开得更大（I 作用）
 *     温度快到了但变化太快 → 收一点防止过冲（D 作用）
 *
 *   PID 就是把这三种调节方式组合起来，让系统自动稳定到目标值
 *
 * 用法：
 *   1. PID_Init() 创建一个控制器，设置 P/I/D 参数
 *   2. 设定目标值：pid.target = 你想要的值
 *   3. 每隔固定时间调用 PID_Calculate()，传入当前实际值
 *   4. 返回值就是控制量（比如电机 PWM）
 */

#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* PID 控制器结构体 — 存储一个 PID 所需的全部参数和状态 */
typedef struct {
    /* ---- 三个核心参数（需要根据实际效果调） ---- */
    float Kp;    /* 比例系数：差距越大，调节越猛（水温差 20° 就猛开热水） */
    float Ki;    /* 积分系数：差距持续越久，调节越强（一直没到目标就加大力度） */
    float Kd;    /* 微分系数：变化越快，越要刹车（防止冲过头） */

    /* ---- 运行时状态 ---- */
    float target;       /* 目标值（你想让系统达到的值） */
    float output;       /* 最新一次的输出值 */
    float integral;     /* 积分累计（误差的总和） */
    float prev_error;   /* 上一次的误差（用于算微分） */

    /* ---- 限幅保护 ---- */
    float max_output;    /* 输出上限（防止电机爆转） */
    float max_integral;  /* 积分上限（防止积分累积过大，叫"积分饱和"） */
} PID_Controller;

/* 初始化：设置 P/I/D 参数和限幅值，其他状态清零 */
void PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float max_out, float max_int);

/* 计算一次 PID 输出
 *   measured = 当前实际测量值（比如当前转速）
 *   返回值 = 控制量（比如该给电机多少 PWM）
 *   调用前先设好 pid->target */
float PID_Calculate(PID_Controller *pid, float measured);

/* 重置：清空积分和历史误差（切换任务时调用，避免残留数据影响） */
void PID_Reset(PID_Controller *pid);

#endif
