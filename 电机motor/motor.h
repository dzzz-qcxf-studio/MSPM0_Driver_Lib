/**
 * @file motor.h
 * @brief 直流电机驱动 — 控制小车左右轮
 *
 * 硬件：TB6612 电机驱动板 + MSPM0G3507
 *
 * TB6612 怎么控制电机：
 *   AIN1/AIN2 控制左轮方向（高/低=正转，低/高=反转，低/低=刹车）
 *   BIN1/BIN2 控制右轮方向（同上）
 *   STBY=高 才能使能驱动板
 *   PWM 信号控制转速（占空比越大转越快）
 *
 * 编码器引脚也定义在这里（因为和电机共用同一个 SysConfig $name）
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* ---- TB6612 方向控制引脚（SysConfig 生成的宏） ---- */
#define MOTOR_AIN1_PORT   DC_MOTOR_AIN1_PORT    /* 左轮方向线 1 */
#define MOTOR_AIN1_PIN    DC_MOTOR_AIN1_PIN     /* PA8 */
#define MOTOR_AIN2_PORT   DC_MOTOR_AIN2_PORT    /* 左轮方向线 2 */
#define MOTOR_AIN2_PIN    DC_MOTOR_AIN2_PIN     /* PA9 */
#define MOTOR_BIN1_PORT   DC_MOTOR_BIN1_PORT    /* 右轮方向线 1 */
#define MOTOR_BIN1_PIN    DC_MOTOR_BIN1_PIN     /* PA0 */
#define MOTOR_BIN2_PORT   DC_MOTOR_BIN2_PORT    /* 右轮方向线 2 */
#define MOTOR_BIN2_PIN    DC_MOTOR_BIN2_PIN     /* PA1 */
#define MOTOR_STBY_PORT   DC_MOTOR_STBY_PORT    /* 驱动板使能引脚 */
#define MOTOR_STBY_PIN    DC_MOTOR_STBY_PIN     /* PB24 */

/* ---- 编码器引脚（也在 motor 的 SysConfig 里配置） ---- */
#define ENCODER_RA_PORT   DC_MOTOR_RA_PORT      /* 右编码器 A 相 */
#define ENCODER_RA_PIN    DC_MOTOR_RA_PIN       /* PA21 — 接中断 */
#define ENCODER_RB_PORT   DC_MOTOR_RB_PORT      /* 右编码器 B 相 */
#define ENCODER_RB_PIN    DC_MOTOR_RB_PIN       /* PA22 — 读方向用 */
#define ENCODER_LA_PORT   DC_MOTOR_LA_PORT      /* 左编码器 A 相 */
#define ENCODER_LA_PIN    DC_MOTOR_LA_PIN       /* PB19 — 接中断 */
#define ENCODER_LB_PORT   DC_MOTOR_LB_PORT      /* 左编码器 B 相 */
#define ENCODER_LB_PIN    DC_MOTOR_LB_PIN       /* PB20 — 读方向用 */

void Motor_Init(void);                         /* 初始化电机和 PID */
void Motor_SetLeft(int16_t speed);             /* 设置左轮速度：-1000~+1000，正=前进 */
void Motor_SetRight(int16_t speed);            /* 设置右轮速度：-1000~+1000 */
void Motor_Stop(void);                         /* 紧急停车 */
void Motor_SetTarget(float left, float right); /* 设置 PID 目标速度（脉冲/10ms） */
void Motor_PID_Update(void);                   /* 10ms 定时中断中调用（自动 PID 闭环） */

#endif
