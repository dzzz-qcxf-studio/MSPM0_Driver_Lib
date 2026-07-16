/**
 * @file motor.c
 * @brief 直流电机驱动实现
 *
 * 这个文件做的事情：
 *   1. 基础控制：设置方向引脚 + PWM 占空比 → 电机转
 *   2. PID 闭环：读编码器 → 算 PID → 调 PWM → 自动保持目标速度
 *
 * TB6612 方向逻辑：
 *   AIN1=1, AIN2=0 → 正转
 *   AIN1=0, AIN2=1 → 反转
 *   AIN1=0, AIN2=0 → 停止（滑行）
 */

#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "mpu6050.h"

/* 10ms 节拍计数（main.c 用它计算经过了多少个 10ms） */
volatile uint32_t tick_10ms = 0;

/* ---- 两个 PID 控制器（左轮一个，右轮一个） ---- */
static PID_Controller pid_left;
static PID_Controller pid_right;

/* 目标速度（单位：脉冲数 / 10ms），正=前进，负=后退 */
static volatile float target_left  = 0;
static volatile float target_right = 0;

/**
 * @brief 设置 PWM 占空比（内部函数）
 * @param ch  通道：0=左轮，1=右轮
 * @param duty 占空比：0~1000（对应 0%~100%）
 *
 * 注意：这里只管 PWM 大小，不管方向
 * 方向由 Motor_SetLeft/SetRight 通过 GPIO 引脚控制
 */
static void Motor_SetPWM(uint8_t ch, int16_t duty)
{
    /* 取绝对值（方向已经在 GPIO 那边设好了） */
    if (duty < 0) duty = -duty;
    /* 限幅到 1000（防止超出定时器范围） */
    if (duty > 1000) duty = 1000;

    /* 写入定时器的比较寄存器，产生 PWM 波形 */
    DL_TimerG_setCaptureCompareValue(PWMAB_INST, (uint32_t)duty,
                                     ch == 0 ? DL_TIMER_CC_0_INDEX
                                             : DL_TIMER_CC_1_INDEX);
}

/**
 * @brief 设置左轮速度
 * @param speed -1000~+1000，正=前进，负=后退，0=停
 */
void Motor_SetLeft(int16_t speed)
{
    if (speed > 0) {
        /* 正转：AIN1=高，AIN2=低 */
        DL_GPIO_setPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN);
    } else if (speed < 0) {
        /* 反转：AIN1=低，AIN2=高 */
        DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_setPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN);
    } else {
        /* 停止：都拉低（滑行，不是刹车） */
        DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN);
        DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN);
    }
    Motor_SetPWM(0, speed);   /* 通道 0 = 左轮 */
}

/**
 * @brief 设置右轮速度（逻辑同左轮，只是引脚不同）
 */
void Motor_SetRight(int16_t speed)
{
    if (speed > 0) {
        DL_GPIO_setPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN);
    } else if (speed < 0) {
        DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_setPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN);
    } else {
        DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN);
        DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN);
    }
    Motor_SetPWM(1, speed);   /* 通道 1 = 右轮 */
}

void Motor_Stop(void)
{
    /* 所有方向引脚拉低 + PWM 归零 → 完全停止 */
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_PIN);
    DL_TimerG_setCaptureCompareValue(PWMAB_INST, 0, DL_TIMER_CC_0_INDEX);
    DL_TimerG_setCaptureCompareValue(PWMAB_INST, 0, DL_TIMER_CC_1_INDEX);
}

void Motor_Init(void)
{
    /* 使能 TB6612 驱动板（STBY 拉高） */
    DL_GPIO_setPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    Motor_Stop();
    /* 启动 PWM 定时器 */
    DL_TimerG_startCounter(PWMAB_INST);

    /* 初始化左右轮的 PID 控制器
     * 参数说明：Kp=20, Ki=0.8, Kd=0.3, 输出限幅=1000, 积分限幅=500
     * 这些是从调车实测中得到的经验值 */
    PID_Init(&pid_left,  20.0f, 0.8f, 0.3f, 1000.0f, 500.0f);
    PID_Init(&pid_right, 20.0f, 0.8f, 0.3f, 1000.0f, 500.0f);
}

void Motor_SetTarget(float left, float right)
{
    /* 外部调用：设置 PID 的目标速度 */
    target_left  = left;
    target_right = right;
}

/**
 * @brief PID 闭环更新（在 10ms 定时中断中调用）
 *
 * __weak 表示这是"弱定义"：
 *   如果用户在 task.c 里重新定义了同名函数，会自动覆盖这里
 *   如果用户没写 task.c，就用这个默认实现
 *
 * 默认逻辑：读编码器 → 算 PID → 驱动电机
 */
__attribute__((weak))
void Motor_PID_Update(void)
{
    tick_10ms++;

    /* 读取并清零编码器计数（得到这 10ms 内转了多少脉冲） */
    int32_t cnt_l = encoder_left_cnt;
    int32_t cnt_r = encoder_right_cnt;
    encoder_left_cnt  = 0;
    encoder_right_cnt = 0;

    /* 把目标速度传给 PID 控制器 */
    pid_left.target  = target_left;
    pid_right.target = target_right;

    /* PID 计算：输入=实际脉冲数，输出=PWM 值 */
    int16_t out_l = (int16_t)PID_Calculate(&pid_left,  (float)cnt_l);
    int16_t out_r = (int16_t)PID_Calculate(&pid_right, (float)cnt_r);

    /* 驱动电机 */
    Motor_SetLeft(out_l);
    Motor_SetRight(out_r);
}
