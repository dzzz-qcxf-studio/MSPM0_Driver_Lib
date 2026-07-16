/**
 * @file board.h
 * @brief 板级配置 — 整个工程的"公共头文件"
 *
 * 这个文件做的事情很简单：
 *   1. 引入 TI 官方的底层配置（时钟、外设初始化等）
 *   2. 定义几个短名称的类型别名，方便后面写代码
 *   3. 声明延时函数，让其他模块能直接调用
 */

#ifndef __BOARD_H__
#define __BOARD_H__

/* TI 官方生成的配置文件（SysConfig 工具自动生成）
 * 里面包含了时钟频率、GPIO/UART/I2C/PWM 等外设的初始化代码 */
#include "ti_msp_dl_config.h"

/* ---- 短名称类型别名 ----
 * 把 uint8_t 简写成 u8，uint16_t 简写成 u16，uint32_t 简写成 u32
 * 这样后面写代码少打几个字，但功能完全一样
 * #ifndef 是为了避免和其他库重复定义 */
#ifndef u8
#define u8 uint8_t       /* 无符号 8 位整数（0~255） */
#endif
#ifndef u16
#define u16 uint16_t     /* 无符号 16 位整数（0~65535） */
#endif
#ifndef u32
#define u32 uint32_t     /* 无符号 32 位整数（0~约42亿） */
#endif

/* ---- 延时函数声明 ----
 * 实际实现在 delay.c 里，这里声明一下让其他文件能用 */
extern void delay_us(uint32_t us);   /* 微秒级延时 */
extern void delay_ms(uint32_t ms);   /* 毫秒级延时 */

/* 空的 printf — 如果代码里有 printf 但没接串口，编译会报错
 * 用这个宏把 printf 替换成空操作，避免编译错误 */
#define lc_printf(...)  ((void)0)

#endif
