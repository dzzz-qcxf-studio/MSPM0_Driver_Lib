/**
 * @file mpu6050.h
 * @brief MPU6050 陀螺仪驱动 — 测量小车转了多少度
 *
 * MPU6050 是啥？
 *   一个六轴传感器（三轴加速度 + 三轴陀螺仪）
 *   我们只用它的 Z 轴陀螺仪，测量小车绕垂直轴的旋转速度
 *   对旋转速度积分，就能得到转过的角度（yaw 角）
 *
 * 工作流程：
 *   1. MPU6050_Init()     → 开机校准（静止时采样 500 次算零偏）
 *   2. MPU6050_Update(dt) → 每 10ms 调用一次，更新 yaw 角
 *   3. MPU6050_GetYaw()   → 获取当前累计转过的角度（度）
 *   4. MPU6050_Reset()    → 把 yaw 清零（重新定义"朝向"）
 *
 * 自动漂移补偿：
 *   陀螺仪有零偏（静止时读数不为 0），会导致 yaw 角缓慢漂移
 *   如果编码器显示左右轮同速（直走），但 yaw 在变，说明是漂移
 *   这时自动修正零偏，让 yaw 稳定
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/* 当前 yaw 角度（度），volatile 因为中断写、主循环读 */
extern volatile float mpu6050_yaw;

void  MPU6050_Init(void);           /* 初始化 + 开机零偏校准 */
void  MPU6050_Reset(void);          /* 重置 yaw 为 0 */
void  MPU6050_Update(float dt);     /* 在定时中断中调用，dt=采样周期(秒) */
float MPU6050_GetYaw(void);         /* 获取当前 yaw 角度（度） */
void  MPU6050_EnableAutoCal(void);  /* 使能运行时自动漂移补偿 */

#endif
