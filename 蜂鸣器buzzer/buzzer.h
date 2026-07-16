/**
 * @file buzzer.h
 * @brief 提示音模块 — 用 LED 闪烁代替蜂鸣器
 *
 * 硬件上 LED 和蜂鸣器可能共用同一个引脚（PA14）
 * 所以代码里操作的是 LED 引脚，效果就是 LED 亮 = 蜂鸣器响
 *
 * 用法：
 *   Buzzer_Init()        初始化（确保 LED 灭）
 *   Buzzer_Beep(500)     亮 500ms 然后灭
 *   Buzzer_ShortBeep()   短促提示（200ms）
 */

#ifndef __BUZZER_H
#define __BUZZER_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

void Buzzer_Init(void);          /* 初始化 */
void Buzzer_Beep(uint16_t ms);   /* 亮指定毫秒后自动灭 */
void Buzzer_ShortBeep(void);     /* 短促提示（200ms） */

#endif
