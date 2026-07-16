/**
 * @file oled.h
 * @brief OLED 显示屏驱动 — 0.96 寸 SSD1306
 *
 * 硬件：128×64 像素的 OLED 屏，通过软件 I2C 通信
 *
 * 显示原理：
 *   屏幕分成 128×64 = 8192 个像素点
 *   所有像素状态存在 OLED_GRAM[128][8] 这个数组里
 *   每个字节控制 8 个垂直像素（位=1 亮，位=0 灭）
 *   调用 OLED_Refresh() 把数组内容一次性发给屏幕
 *
 * 常用操作：
 *   OLED_Init()                    初始化屏幕
 *   OLED_Clear()                   清屏
 *   OLED_ShowString(0,0,"Hello")   在指定位置显示文字
 *   OLED_ShowNum(0,2,12345,5,16)   显示数字
 *   OLED_Refresh()                 刷新到屏幕
 */

#ifndef __OLED_H
#define __OLED_H

#include "ti_msp_dl_config.h"

#define OLED_CMD  0    /* 命令模式：配置屏幕参数 */
#define OLED_DATA 1    /* 数据模式：写入显示内容 */

void OLED_Init(void);
void OLED_ColorTurn(uint8_t i);                                  /* 0=正常色，1=反色 */
void OLED_DisplayTurn(uint8_t i);                                /* 0=正常，1=翻转180° */
void OLED_WR_Byte(uint8_t dat, uint8_t mode);                   /* 写一个字节（底层） */
void OLED_DisPlay_On(void);                                      /* 开显示 */
void OLED_DisPlay_Off(void);                                     /* 关显示 */
void OLED_Refresh(void);                                         /* 刷新显存到屏幕 */
void OLED_Clear(void);                                           /* 清屏 */
void OLED_DrawPoint(uint8_t x, uint8_t y);                      /* 画一个点 */
void OLED_ClearPoint(uint8_t x, uint8_t y);                     /* 擦一个点 */
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2);  /* 画线 */
void OLED_DrawCircle(uint8_t x, uint8_t y, uint8_t r);          /* 画圆 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size1);     /* 显示一个字符 */
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t size1);  /* 显示字符串 */
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size1); /* 显示数字 */
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t num, uint8_t size1);  /* 显示汉字 */
void OLED_ShowPicture(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t BMP[]); /* 显示图片 */

#endif
