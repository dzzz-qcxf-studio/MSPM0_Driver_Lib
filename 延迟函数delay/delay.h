/**
 * @file delay.h
 * @brief 延时函数 — 让程序"等一等"
 *
 * 提供两个函数：
 *   delay_us(微秒) — 精确短延时，用于 I2C 时序等
 *   delay_ms(毫秒) — 粗略长延时，用于等待传感器启动等
 *
 * 原理：让 CPU 空转指定的时钟周期数来实现等待
 */

#ifndef DELAY_H
#define DELAY_H

#include "ti_msp_dl_config.h"

void delay_ms(uint32_t ms);   /* 延时指定毫秒 */
void delay_us(uint32_t us);   /* 延时指定微秒 */

#endif
