/**
 * @file encoder.c
 * @brief 编码器驱动实现
 *
 * 工作原理：
 *   编码器的 A 相信号接在 GPIO 引脚上，配置为上升沿中断
 *   每次 A 相来一个上升沿（轮子转过一小格），触发 GROUP1_IRQHandler
 *   中断里读 B 相电平：
 *     B=高 → 正转 → 计数器 +1
 *     B=低 → 反转 → 计数器 -1
 *
 * 引脚分配（由 SysConfig 配置）：
 *   左编码器：A=PA21（中断），B=PA22（读方向）
 *   右编码器：A=PB19（中断），B=PB20（读方向）
 */

#include "encoder.h"
#include "motor.h"   /* 用 motor.h 里定义的编码器引脚宏（ENCODER_*_PORT/PIN） */

/* ---- 脉冲计数 ----
 * volatile 告诉编译器：这个变量可能随时被中断改变
 * 如果不加 volatile，编译器可能把它缓存到寄存器里，导致主循环读到旧值 */
volatile int32_t encoder_left_cnt  = 0;
volatile int32_t encoder_right_cnt = 0;

void Encoder_Init(void)
{
    /* 清零计数器 */
    encoder_left_cnt  = 0;
    encoder_right_cnt = 0;

    /* 使能 GPIO 中断
     * SysConfig 已经配置好了引脚为"上升沿触发中断"
     * 这里只需要打开 NVIC（中断控制器）的开关 */
    NVIC_EnableIRQ(GPIOA_INT_IRQn);   /* PA21 (左编码器 A) 的中断 */
    NVIC_EnableIRQ(GPIOB_INT_IRQn);   /* PB19 (右编码器 A) 的中断 */
}

/**
 * @brief GPIO 中断处理函数 — 编码器脉冲触发时自动调用
 *
 * GPIOA 和 GPIOB 的中断共用同一个入口（GROUP1_IRQHandler）
 * 所以需要分别检查是哪个引脚触发的
 *
 * 注意：这个函数名是固定的，不能改（芯片手册里规定的）
 */
void GROUP1_IRQHandler(void)
{
    /* ---- 处理左编码器 ---- */
    uint32_t pendingA = DL_GPIO_getEnabledInterruptStatus(GPIOA, 0xFFFFFFFF);
    if (pendingA & ENCODER_LA_PIN) {
        /* A 相上升沿来了，读 B 相判断方向 */
        if (DL_GPIO_readPins(ENCODER_LB_PORT, ENCODER_LB_PIN))
            encoder_left_cnt++;    /* B=高 → 正转 */
        else
            encoder_left_cnt--;    /* B=低 → 反转 */
        /* 清除中断标志（告诉芯片"这个中断我处理完了"） */
        DL_GPIO_clearInterruptStatus(GPIOA, ENCODER_LA_PIN);
    }

    /* ---- 处理右编码器 ---- */
    uint32_t pendingB = DL_GPIO_getEnabledInterruptStatus(GPIOB, 0xFFFFFFFF);
    if (pendingB & ENCODER_RA_PIN) {
        if (DL_GPIO_readPins(ENCODER_RB_PORT, ENCODER_RB_PIN))
            encoder_right_cnt++;   /* B=高 → 正转 */
        else
            encoder_right_cnt--;   /* B=低 → 反转 */
        DL_GPIO_clearInterruptStatus(GPIOB, ENCODER_RA_PIN);
    }
}
