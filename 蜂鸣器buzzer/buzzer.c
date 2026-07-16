/**
 * @file buzzer.c
 * @brief 提示音模块实现
 *
 * 原理很简单：拉高 GPIO → 等指定时间 → 拉低 GPIO
 * 引脚由 SysConfig 配置，宏名是 LED_PORT 和 LED_D0_PIN
 */

#include "buzzer.h"
#include "delay.h"

void Buzzer_Init(void)
{
    /* 上电后确保 LED 灭（引脚拉低） */
    DL_GPIO_clearPins(LED_PORT, LED_D0_PIN);
}

void Buzzer_Beep(uint16_t ms)
{
    DL_GPIO_setPins(LED_PORT, LED_D0_PIN);    /* LED 亮 */
    delay_ms(ms);                               /* 等指定时间 */
    DL_GPIO_clearPins(LED_PORT, LED_D0_PIN);  /* LED 灭 */
}

void Buzzer_ShortBeep(void)
{
    Buzzer_Beep(200);   /* 短促响 200ms */
}
