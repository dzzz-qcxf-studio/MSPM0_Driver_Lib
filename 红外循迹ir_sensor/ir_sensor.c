/**
 * @file ir_sensor.c
 * @brief 8 路红外循迹传感器实现
 *
 * IR_GetError() 的加权平均算法：
 *   给每个传感器分配一个权重（最左=-700，最右=+700）
 *   黑线在中间 → 正负权重抵消 → 偏差≈0（车在线上）
 *   黑线偏左 → 负权重多 → 偏差为负（需要右转）
 *   黑线偏右 → 正权重多 → 偏差为正（需要左转）
 */

#include "ir_sensor.h"

/* 8 路传感器的 GPIO 引脚映射表
 * 由 SysConfig 生成的宏（HUIDU_S1~S8）决定 */
static const struct {
    GPIO_Regs *port;    /* GPIO 端口（GPIOA 或 GPIOB） */
    uint32_t   pin;     /* 引脚号 */
} ir_sensors[IR_NUM] = {
    { HUIDU_S1_PORT, HUIDU_S1_PIN },   /* PA18 - 最右 */
    { HUIDU_S2_PORT, HUIDU_S2_PIN },   /* PB8  */
    { HUIDU_S3_PORT, HUIDU_S3_PIN },   /* PB9  */
    { HUIDU_S4_PORT, HUIDU_S4_PIN },   /* PA23 */
    { HUIDU_S5_PORT, HUIDU_S5_PIN },   /* PA24 */
    { HUIDU_S6_PORT, HUIDU_S6_PIN },   /* PA25 */
    { HUIDU_S7_PORT, HUIDU_S7_PIN },   /* PA26 */
    { HUIDU_S8_PORT, HUIDU_S8_PIN },   /* PA27 - 最左 */
};

void IR_Init(void)
{
    /* GPIO 输入模式已在 SysConfig 中配置好，这里不需要额外操作 */
}

/**
 * @brief 读取 8 路传感器的当前状态
 * @param values 输出数组，长度至少 8
 *              values[i]=1 表示第 i 个传感器看到白色
 *              values[i]=0 表示第 i 个传感器看到黑线
 */
void IR_Read(uint8_t *values)
{
    for (uint8_t i = 0; i < IR_NUM; i++) {
        values[i] = DL_GPIO_readPins(ir_sensors[i].port, ir_sensors[i].pin) ? 1 : 0;
    }
}

/**
 * @brief 计算小车相对黑线的偏差（加权平均法）
 * @param values IR_Read() 读到的传感器状态
 * @return 偏差值：-700~+700
 *         0 = 车在线上（中间传感器在线上）
 *         负值 = 黑线在车左边（需要右转修正）
 *         正值 = 黑线在车右边（需要左转修正）
 *
 * 权重分配：
 *   S1(最右) = +700   S5(中左) = +100
 *   S2       = +500   S6       = -300
 *   S3       = +300   S7       = -500
 *   S4(中间) = +100   S8(最左) = -700
 *
 * 只有中间传感器在线上：权重 +100 和 -100 抵消 → 偏差≈0
 * 只有最左传感器在线上：偏差 ≈ -700 → 强烈右转
 */
int16_t IR_GetError(uint8_t *values)
{
    static const int16_t weight[IR_NUM] = {
        -700, -500, -300, -100, 100, 300, 500, 700
    };

    int32_t sum = 0;   /* 加权总和 */
    uint8_t cnt = 0;   /* 在线上的传感器数量 */

    for (uint8_t i = 0; i < IR_NUM; i++) {
        if (values[i]) {        /* 只统计看到白色的传感器 */
            sum += weight[i];   /* 加上对应权重 */
            cnt++;
        }
    }

    /* 除以在线上的传感器数量，得到平均偏差
     * 如果没有传感器在线上（全黑或全白），返回 0 */
    return cnt ? (int16_t)(sum / cnt) : 0;
}
