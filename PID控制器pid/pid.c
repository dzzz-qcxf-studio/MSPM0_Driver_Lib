/**
 * @file pid.c
 * @brief PID 控制器实现
 *
 * 公式：输出 = Kp×误差 + Ki×误差累计 + Kd×误差变化量
 *
 * 每次调用 PID_Calculate() 做三件事：
 *   1. 算出当前误差（目标 - 实际）
 *   2. 用误差更新积分和微分
 *   3. 三个分量加起来，限幅后输出
 */

#include "pid.h"

void PID_Init(PID_Controller *pid, float kp, float ki, float kd,
              float max_out, float max_int)
{
    /* 存入三个核心参数 */
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;

    /* 目标和输出先清零，使用时再设 */
    pid->target = 0;
    pid->output = 0;

    /* 积分和历史误差清零 */
    pid->integral   = 0;
    pid->prev_error = 0;

    /* 记录限幅值 */
    pid->max_output   = max_out;   /* 输出不能超过这个值 */
    pid->max_integral = max_int;   /* 积分不能超过这个值 */
}

float PID_Calculate(PID_Controller *pid, float measured)
{
    /* ---- 第一步：算误差 ----
     * 误差 = 目标值 - 实际值
     * 正数说明"还没到"，负数说明"过头了" */
    float error = pid->target - measured;

    /* ---- 第二步：更新积分（I） ----
     * 把每次的误差累加起来
     * 作用：如果误差一直存在，积分会越来越大，输出也会慢慢加大
     * 问题：积分可能无限增大（叫"积分饱和"），所以要限幅 */
    pid->integral += error;
    if (pid->integral >  pid->max_integral) pid->integral =  pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;

    /* ---- 第三步：算微分（D） ----
     * 微分 = 本次误差 - 上次误差
     * 作用：如果误差变化很快（要冲过头了），微分会很大，起到刹车效果 */
    float derivative = error - pid->prev_error;

    /* 保存本次误差，下次算微分要用 */
    pid->prev_error = error;

    /* ---- 第四步：三个分量加起来 ----
     * P 项：误差越大输出越大（主要力量）
     * I 项：消除长期偏差（比如轮子负载大，P 推不动，I 会慢慢加力）
     * D 项：抑制快速变化（防止振荡） */
    pid->output = pid->Kp * error
                + pid->Ki * pid->integral
                + pid->Kd * derivative;

    /* ---- 第五步：输出限幅 ----
     * 防止输出值超出电机能接受的范围 */
    if (pid->output >  pid->max_output) pid->output =  pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;

    return pid->output;
}

void PID_Reset(PID_Controller *pid)
{
    /* 清空所有运行时状态，但保留参数（Kp/Ki/Kd）和限幅值
     * 切换任务时调用，避免上一次的积分残留影响新的控制 */
    pid->integral   = 0;
    pid->prev_error = 0;
    pid->output     = 0;
}
