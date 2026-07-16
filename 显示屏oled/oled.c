/**
 * @file oled.c
 * @brief OLED 显示屏驱动实现
 *
 * 这个文件包含两部分：
 *   1. 软件 I2C 底层：手动控制 SDA/SCL 引脚实现 I2C 通信
 *   2. OLED 驱动：用 I2C 发命令/数据控制屏幕显示
 *
 * 软件 I2C 原理（和硬件 I2C 功能一样，只是用 GPIO 手动模拟时序）：
 *   SDA = 数据线（发 0 或 1）
 *   SCL = 时钟线（每来一个脉冲，读/写一位数据）
 *   起始信号：SDA 从高变低（SCL 为高时）
 *   停止信号：SDA 从低变高（SCL 为高时）
 */

#include "oled.h"
#include "oledfont.h"   /* 字体数据（ASCII 点阵） */
#include "delay.h"

/* ================================================================
 *  软件 I2C 底层 — 用 GPIO 手动模拟 I2C 时序
 *  引脚由 SysConfig 的 $name="OLED_I2C" 决定
 * ================================================================ */

/* SDA 设为输出模式 */
#define SDA_OUT()   {                                                       \
                         DL_GPIO_initDigitalOutput(OLED_I2C_SDA_IOMUX);     \
                         DL_GPIO_setPins(OLED_I2C_PORT, OLED_I2C_SDA_PIN);  \
                         DL_GPIO_enableOutput(OLED_I2C_PORT, OLED_I2C_SDA_PIN); \
                     }

/* SDA 设为输入模式（读 ACK 信号时需要） */
#define SDA_IN()    { DL_GPIO_initDigitalInput(OLED_I2C_SDA_IOMUX); }

/* 读取 SDA 引脚电平（0 或 1） */
#define SDA_GET()   ( ( ( DL_GPIO_readPins(OLED_I2C_PORT, OLED_I2C_SDA_PIN) & OLED_I2C_SDA_PIN ) > 0 ) ? 1 : 0 )

/* 控制 SDA 引脚电平 */
#define SDA(x)      ( (x) ? (DL_GPIO_setPins(OLED_I2C_PORT, OLED_I2C_SDA_PIN))    \
                           : (DL_GPIO_clearPins(OLED_I2C_PORT, OLED_I2C_SDA_PIN)) )

/* 控制 SCL 引脚电平 */
#define SCL(x)      ( (x) ? (DL_GPIO_setPins(OLED_I2C_PORT, OLED_I2C_SCL_PIN))    \
                           : (DL_GPIO_clearPins(OLED_I2C_PORT, OLED_I2C_SCL_PIN)) )

/**
 * @brief I2C 起始信号
 * SCL 为高时，SDA 从高变低 → 告诉从设备"要开始通信了"
 */
static void I2C_Start(void)
{
    SDA_OUT();
    SCL(1);
    SDA(0);

    SDA(1);         /* SDA 先拉高 */
    delay_us(5);
    SDA(0);         /* 再拉低 → 产生下降沿 = 起始信号 */
    delay_us(5);

    SCL(0);         /* 时钟拉低，准备发数据 */
}

/**
 * @brief I2C 停止信号
 * SCL 为高时，SDA 从低变高 → 告诉从设备"通信结束"
 */
static void I2C_Stop(void)
{
    SDA_OUT();
    SCL(0);
    SDA(0);

    SCL(1);         /* 时钟拉高 */
    delay_us(5);
    SDA(1);         /* SDA 拉高 → 产生上升沿 = 停止信号 */
    delay_us(5);
}

/**
 * @brief 等待从设备应答（ACK）
 * @return 0=收到应答（正常），1=超时无应答（出错）
 *
 * 原理：发完一个字节后，从设备会把 SDA 拉低表示"收到了"
 * 如果 SDA 一直为高，说明从设备没响应（可能没接或挂了）
 */
static unsigned char I2C_WaitAck(void)
{
    char ack = 0;
    unsigned char ack_flag = 10;   /* 最多等 10 次（约 50us） */

    SCL(0);
    SDA(1);     /* 释放 SDA（拉高），让从设备能拉低它 */
    SDA_IN();   /* 切换为输入模式，准备读从设备的应答 */

    SCL(1);     /* 时钟拉高，让从设备发出应答信号 */
    while ((SDA_GET() == 1) && (ack_flag)) {
        ack_flag--;        /* SDA 还是高 → 从设备还没应答 → 继续等 */
        delay_us(5);
    }

    if (ack_flag <= 0) {
        /* 超时了，从设备没应答 → 发停止信号，返回错误 */
        I2C_Stop();
        return 1;
    } else {
        /* 收到应答（SDA 被从设备拉低了） */
        SCL(0);
        SDA_OUT();   /* 切回输出模式 */
    }
    return ack;
}

/**
 * @brief 发送一个字节（8 位）
 * @param dat 要发送的字节
 *
 * 原理：从高位到低位，逐位放到 SDA 上，每放一位就给一个时钟脉冲
 */
static void Send_Byte(uint8_t dat)
{
    int i = 0;
    SDA_OUT();
    SCL(0);

    for (i = 0; i < 8; i++) {
        /* 取出最高位放到 SDA 上 */
        SDA((dat & 0x80) >> 7);
        delay_us(1);
        SCL(1);         /* 时钟脉冲：从设备在这个边沿读取 SDA */
        delay_us(5);
        SCL(0);
        delay_us(5);
        dat <<= 1;      /* 左移一位，准备发下一位 */
    }
}

/* ================================================================
 *  OLED 驱动 — 用 I2C 控制 SSD1306 屏幕
 * ================================================================ */

/* 显存数组：128 列 × 8 页，每页控制 8 行像素
 * 实际屏幕 128×64 像素，分成 8 页（每页 8 行）
 * OLED_GRAM[x][y] 的每一位对应一个像素（1=亮，0=灭） */
uint8_t OLED_GRAM[144][8];

extern void delay_ms(uint32_t ms);

/**
 * @brief 设置显示颜色模式
 * @param i  0=正常显示（黑底白字），1=反色显示（白底黑字）
 */
void OLED_ColorTurn(uint8_t i)
{
    if (i == 0) OLED_WR_Byte(0xA6, OLED_CMD);   /* 正常色 */
    if (i == 1) OLED_WR_Byte(0xA7, OLED_CMD);   /* 反色 */
}

/**
 * @brief 设置显示方向
 * @param i  0=正常，1=旋转 180°
 */
void OLED_DisplayTurn(uint8_t i)
{
    if (i == 0) {
        OLED_WR_Byte(0xC8, OLED_CMD);   /* 正常扫描方向 */
        OLED_WR_Byte(0xA1, OLED_CMD);
    }
    if (i == 1) {
        OLED_WR_Byte(0xC0, OLED_CMD);   /* 翻转扫描方向 */
        OLED_WR_Byte(0xA0, OLED_CMD);
    }
}

/**
 * @brief 向 OLED 写一个字节（底层通信）
 * @param dat  要写的数据
 * @param mode 0=命令（配置参数），1=数据（显示内容）
 *
 * I2C 通信流程：
 *   起始 → 发设备地址(0x78) → 等应答 → 发命令/数据标志 → 等应答 → 发数据 → 等应答 → 停止
 */
void OLED_WR_Byte(uint8_t dat, uint8_t mode)
{
    I2C_Start();
    Send_Byte(0x78);                    /* OLED 的 I2C 地址（固定） */
    if (I2C_WaitAck()) { I2C_Stop(); return; }
    Send_Byte(mode ? 0x40 : 0x00);     /* 0x40=数据，0x00=命令 */
    if (I2C_WaitAck()) { I2C_Stop(); return; }
    Send_Byte(dat);                     /* 实际数据 */
    if (I2C_WaitAck()) { I2C_Stop(); return; }
    I2C_Stop();
}

void OLED_DisPlay_On(void)
{
    OLED_WR_Byte(0x8D, OLED_CMD);   /* 使能电荷泵（供电用） */
    OLED_WR_Byte(0x14, OLED_CMD);   /* 开启电荷泵 */
    OLED_WR_Byte(0xAF, OLED_CMD);   /* 开显示 */
}

void OLED_DisPlay_Off(void)
{
    OLED_WR_Byte(0x8D, OLED_CMD);   /* 使能电荷泵 */
    OLED_WR_Byte(0x10, OLED_CMD);   /* 关闭电荷泵 */
    OLED_WR_Byte(0xAE, OLED_CMD);   /* 关显示 */
}

/**
 * @brief 把显存数组的内容刷新到屏幕
 *
 * 遍历 8 页 × 128 列，逐字节发送给 OLED
 * 调用任何修改 OLED_GRAM 的函数后，都需要调这个才能看到效果
 */
void OLED_Refresh(void)
{
    uint8_t page, col;
    for (page = 0; page < 8; page++) {
        OLED_WR_Byte(0xB0 + page, OLED_CMD);   /* 设置页地址 */
        OLED_WR_Byte(0x00, OLED_CMD);           /* 设置列地址低 4 位 */
        OLED_WR_Byte(0x10, OLED_CMD);           /* 设置列地址高 4 位 */
        for (col = 0; col < 128; col++) {
            OLED_WR_Byte(OLED_GRAM[col][page], OLED_DATA);
        }
    }
}

/**
 * @brief 清屏（把显存全部清零，然后刷新）
 */
void OLED_Clear(void)
{
    uint8_t page, col;
    for (page = 0; page < 8; page++) {
        for (col = 0; col < 128; col++) {
            OLED_GRAM[col][page] = 0;
        }
    }
    OLED_Refresh();
}

/**
 * @brief 画一个点亮的像素点
 * @param x  列坐标（0~127）
 * @param y  行坐标（0~63）
 */
void OLED_DrawPoint(uint8_t x, uint8_t y)
{
    uint8_t page = y / 8;        /* 算出在第几页 */
    uint8_t bit_pos = y % 8;     /* 算出在该页的第几位 */
    uint8_t mask = 1 << bit_pos; /* 构造掩码 */
    OLED_GRAM[x][page] |= mask;  /* 对应位置 1（点亮） */
}

/**
 * @brief 擦除一个像素点
 * @param x  列坐标（0~127）
 * @param y  行坐标（0~63）
 */
void OLED_ClearPoint(uint8_t x, uint8_t y)
{
    uint8_t page = y / 8;
    uint8_t bit_pos = y % 8;
    uint8_t mask = 1 << bit_pos;
    OLED_GRAM[x][page] &= ~mask;  /* 对应位清 0（熄灭） */
}

/**
 * @brief 画一条直线
 * @param x1,y1 起点坐标
 * @param x2,y2 终点坐标
 *
 * 只支持水平线、垂直线和近似斜线
 */
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    uint8_t i, k, k1, k2;

    /* 边界检查：只处理从左上到右下的线 */
    if ((x1 < 0) || (x2 > 128) || (y1 < 0) || (y2 > 64) || (x1 > x2) || (y1 > y2))
        return;

    if (x1 == x2) {
        /* 垂直线：x 不变，y 递增 */
        for (i = 0; i < (y2 - y1); i++)
            OLED_DrawPoint(x1, y1 + i);
    } else if (y1 == y2) {
        /* 水平线：y 不变，x 递增 */
        for (i = 0; i < (x2 - x1); i++)
            OLED_DrawPoint(x1 + i, y1);
    } else {
        /* 斜线：用整数近似算斜率 */
        k1 = y2 - y1;   /* y 方向增量 */
        k2 = x2 - x1;   /* x 方向增量 */
        k = k1 * 10 / k2;  /* 斜率 × 10（用整数代替浮点） */
        for (i = 0; i < (x2 - x1); i++)
            OLED_DrawPoint(x1 + i, y1 + i * k / 10);
    }
}

/**
 * @brief 画圆（Bresenham 算法）
 * @param x,y  圆心坐标
 * @param r    半径
 */
void OLED_DrawCircle(uint8_t x, uint8_t y, uint8_t r)
{
    int a = 0, b = r, num;
    /* 从圆的顶部开始，逐列扫描，利用对称性画 8 个点 */
    while (2 * b * b >= r * r) {
        OLED_DrawPoint(x + a, y - b);   /* 上 */
        OLED_DrawPoint(x - a, y - b);
        OLED_DrawPoint(x - a, y + b);   /* 下 */
        OLED_DrawPoint(x + a, y + b);
        OLED_DrawPoint(x + b, y + a);   /* 右 */
        OLED_DrawPoint(x + b, y - a);
        OLED_DrawPoint(x - b, y - a);   /* 左 */
        OLED_DrawPoint(x - b, y + a);
        a++;
        num = (a * a + b * b) - r * r;
        if (num > 0) { b--; a--; }   /* 修正：如果偏出去了就退回 */
    }
}

/**
 * @brief 显示一个 ASCII 字符
 * @param x,y    左上角坐标
 * @param chr    要显示的字符（ASCII 码）
 * @param size1  字体大小：12=12×6，16=16×8，24=24×12
 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size1)
{
    uint8_t i, m, temp, size2, chr1;
    uint8_t y0 = y;

    /* 计算字体数据的字节数 */
    size2 = (size1 / 8 + ((size1 % 8) ? 1 : 0)) * (size1 / 2);
    /* 字符在字体数组中的索引（空格=0，!=1，...） */
    chr1 = chr - ' ';

    for (i = 0; i < size2; i++) {
        /* 根据字号选择对应的字体数组 */
        if (size1 == 12)      temp = asc2_1206[chr1][i];
        else if (size1 == 16) temp = asc2_1608[chr1][i];
        else if (size1 == 24) temp = asc2_2412[chr1][i];
        else return;

        /* 逐位绘制像素 */
        for (m = 0; m < 8; m++) {
            if (temp & 0x80)
                OLED_DrawPoint(x, y);    /* 位=1 → 画点 */
            else
                OLED_ClearPoint(x, y);   /* 位=0 → 擦点 */
            temp <<= 1;
            y++;
            if ((y - y0) == size1) {
                /* 画完一列，换到下一列 */
                y = y0;
                x++;
                break;
            }
        }
    }
}

/**
 * @brief 显示字符串
 * @param x,y    起始坐标
 * @param chr    字符串（以 '\0' 结尾）
 * @param size1  字体大小
 */
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr, uint8_t size1)
{
    while ((*chr >= ' ') && (*chr <= '~')) {
        OLED_ShowChar(x, y, *chr, size1);
        x += size1 / 2;           /* 下一个字符的位置（字体宽度的一半） */
        if (x > 128 - size1) {    /* 超出屏幕右边 → 换行 */
            x = 0;
            y += size1;
        }
        chr++;
    }
}

/**
 * @brief 计算 m 的 n 次方（用于数字显示）
 */
uint32_t OLED_Pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--) result *= m;
    return result;
}

/**
 * @brief 显示数字
 * @param x,y    左上角坐标
 * @param num    要显示的数字
 * @param len    显示几位（不足补零）
 * @param size1  字体大小
 */
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size1)
{
    uint8_t t, digit;
    for (t = 0; t < len; t++) {
        /* 从高位到低位逐个取出每一位数字 */
        digit = (num / OLED_Pow(10, len - t - 1)) % 10;
        OLED_ShowChar(x + (size1 / 2) * t, y, digit + '0', size1);
    }
}

/**
 * @brief 显示汉字
 * @param x,y    左上角坐标
 * @param num    汉字在字库中的序号
 * @param size1  字体大小（16/24/32/64）
 */
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t num, uint8_t size1)
{
    uint8_t i, m, n = 0, temp, chr1;
    uint8_t x0 = x, y0 = y;
    uint8_t pages = size1 / 8;   /* 汉字占几页 */

    while (pages--) {
        chr1 = num * size1 / 8 + n;
        n++;
        for (i = 0; i < size1; i++) {
            if (size1 == 16)      temp = Hzk1[chr1][i];
            else if (size1 == 24) temp = Hzk2[chr1][i];
            else if (size1 == 32) temp = Hzk3[chr1][i];
            else if (size1 == 64) temp = Hzk4[chr1][i];
            else return;
            for (m = 0; m < 8; m++) {
                if (temp & 0x01)
                    OLED_DrawPoint(x, y);
                else
                    OLED_ClearPoint(x, y);
                temp >>= 1;
                y++;
            }
            x++;
            if ((x - x0) == size1) { x = x0; y0 = y0 + 8; }
            y = y0;
        }
    }
}

/**
 * @brief 设置显存写入位置（内部函数）
 */
void OLED_WR_BP(uint8_t x, uint8_t y)
{
    OLED_WR_Byte(0xB0 + y, OLED_CMD);              /* 页地址 */
    OLED_WR_Byte(((x & 0xF0) >> 4) | 0x10, OLED_CMD);  /* 列地址高 4 位 */
    OLED_WR_Byte((x & 0x0F) | 0x01, OLED_CMD);    /* 列地址低 4 位 */
}

/**
 * @brief 显示图片
 * @param x0,y0  左上角坐标
 * @param x1,y1  右下角坐标
 * @param BMP    图片数据数组
 */
void OLED_ShowPicture(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t BMP[])
{
    uint32_t j = 0;
    uint8_t x, y;
    for (y = y0; y < y1; y++) {
        OLED_WR_BP(x0, y);
        for (x = x0; x < x1; x++) {
            OLED_WR_Byte(BMP[j], OLED_DATA);
            j++;
        }
    }
}

/**
 * @brief OLED 初始化（发送配置命令序列）
 *
 * 这些命令是 SSD1306 芯片手册里的标准初始化流程
 * 主要配置：显示时钟、复用率、显示偏移、起始行、电荷泵等
 */
void OLED_Init(void)
{
    SDA_OUT();
    delay_ms(100);   /* 等屏幕上电稳定 */

    OLED_WR_Byte(0xAE, OLED_CMD);   /* 关显示（配置完再开） */
    OLED_WR_Byte(0x00, OLED_CMD);   /* 设置低列地址 */
    OLED_WR_Byte(0x10, OLED_CMD);   /* 设置高列地址 */
    OLED_WR_Byte(0x40, OLED_CMD);   /* 设置起始行 */
    OLED_WR_Byte(0x81, OLED_CMD);   /* 设置对比度 */
    OLED_WR_Byte(0xCF, OLED_CMD);   /* 对比度值 */
    OLED_WR_Byte(0xA1, OLED_CMD);   /* 段重映射（左右翻转） */
    OLED_WR_Byte(0xC8, OLED_CMD);   /* 行扫描方向（上下翻转） */
    OLED_WR_Byte(0xA6, OLED_CMD);   /* 正常显示（非反色） */
    OLED_WR_Byte(0xA8, OLED_CMD);   /* 设置复用率 */
    OLED_WR_Byte(0x3F, OLED_CMD);   /* 1/64 占空比 */
    OLED_WR_Byte(0xD3, OLED_CMD);   /* 显示偏移 */
    OLED_WR_Byte(0x00, OLED_CMD);   /* 无偏移 */
    OLED_WR_Byte(0xD5, OLED_CMD);   /* 显示时钟分频 */
    OLED_WR_Byte(0x80, OLED_CMD);   /* 默认分频 */
    OLED_WR_Byte(0xD9, OLED_CMD);   /* 预充电周期 */
    OLED_WR_Byte(0xF1, OLED_CMD);
    OLED_WR_Byte(0xDA, OLED_CMD);   /* COM 引脚配置 */
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD);   /* VCOMH 电压 */
    OLED_WR_Byte(0x40, OLED_CMD);
    OLED_WR_Byte(0x20, OLED_CMD);   /* 寻址模式 */
    OLED_WR_Byte(0x02, OLED_CMD);   /* 页寻址模式 */
    OLED_WR_Byte(0x8D, OLED_CMD);   /* 电荷泵 */
    OLED_WR_Byte(0x14, OLED_CMD);   /* 使能电荷泵 */
    OLED_WR_Byte(0xA4, OLED_CMD);   /* 正常显示（非全亮） */
    OLED_WR_Byte(0xA6, OLED_CMD);   /* 正常色（非反色） */
    OLED_WR_Byte(0xAF, OLED_CMD);   /* 开显示 */
    OLED_Clear();
}
