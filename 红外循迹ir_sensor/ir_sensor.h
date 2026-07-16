/**
 * @file ir_sensor.h
 * @brief 8 路红外循迹传感器 — 让小车"看见"地上的黑线
 *
 * 原理：
 *   每个传感器包含一个红外发射管和一个接收管
 *   照到白色地面 → 反射强 → 输出高电平 (1)
 *   照到黑色线条 → 反射弱 → 输出低平 (0)
 *
 * 8 个传感器排成一排，装在小车底部
 * 通过判断哪些传感器看到黑线，就能知道小车相对黑线的位置
 *
 * 引脚分配（S1=最右，S8=最左）：
 *   S1=PA18, S2=PB8, S3=PB9, S4=PA23
 *   S5=PA24, S6=PA25, S7=PA26, S8=PA27
 */

#ifndef __IR_SENSOR_H
#define __IR_SENSOR_H

#include "ti_msp_dl_config.h"
#include <stdint.h"

#define IR_NUM  8   /* 传感器数量 */

void    IR_Init(void);                    /* 初始化（SysConfig 已配置 GPIO） */
void    IR_Read(uint8_t *values);         /* 读取 8 路传感器状态到数组 */
int16_t IR_GetError(uint8_t *values);     /* 计算偏差值（加权平均） */

#endif
