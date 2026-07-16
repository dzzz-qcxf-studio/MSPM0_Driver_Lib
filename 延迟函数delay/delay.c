/**
 * @file delay.c
 * @brief 延时函数实现
 *
 * 原理：
 *   CPU 每秒跑 CPUCLK_FREQ 个时钟周期（比如 80MHz = 每秒 8000 万次）
 *   delay_cycles() 是 TI 官方提供的函数，让 CPU 空转指定周期数
 *   我们把"毫秒/微秒"换算成"时钟周期数"，调用 delay_cycles 就行了
 *
 * 注意：延时期间 CPU 在忙等（干不了别的事），适合短时间等待
 */

#include "delay.h"

void delay_ms(uint32_t ms)
{
    /* 分段计算，避免大数值溢出
     * 比如 80MHz 下，1ms = 80000 个周期
     * 如果直接算 60000ms 的周期数会超过 uint32_t 的最大值
     * 所以每次最多算 50ms，循环累加 */
    while (ms > 0) {
        uint32_t chunk = (ms > 50) ? 50 : ms;
        uint32_t cycles = (CPUCLK_FREQ / 1000) * chunk;
        delay_cycles(cycles);
        ms -= chunk;
    }
}

void delay_us(uint32_t us)
{
    /* 微秒级一般数值小，不会溢出，直接算
     * 比如 80MHz 下，1us = 80 个周期 */
    uint32_t cycles = (CPUCLK_FREQ / 1000000) * us;
    delay_cycles(cycles);
}
