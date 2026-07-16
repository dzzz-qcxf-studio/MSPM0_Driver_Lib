#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/* 陀螺仪 yaw 角度（度），volatile 供中断/主循环共享 */
extern volatile float mpu6050_yaw;

void  MPU6050_Init(void);
void  MPU6050_Reset(void);           /* 重置 yaw 为 0 */
void  MPU6050_Update(float dt);      /* 在定时中断中调用，dt=采样周期(秒) */
float MPU6050_GetYaw(void);          /* 获取当前 yaw 角度 */
void  MPU6050_EnableAutoCal(void);   /* 使能运行时自动漂移补偿 */

#endif
