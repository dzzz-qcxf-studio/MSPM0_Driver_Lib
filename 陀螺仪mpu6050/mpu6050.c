/**
 * @file mpu6050.c
 * @brief MPU6050 陀螺仪驱动 + yaw 角融合
 *
 * 这个文件包含三部分：
 *   1. I2C 底层读写（和 MPU6050 芯片通信）
 *   2. 硬件初始化（配置采样率、量程等）
 *   3. yaw 角计算（陀螺仪数据积分 + 漂移补偿）
 *
 * I2C 通信原理：
 *   I2C 是一种两线制串行通信协议（SDA=数据，SCL=时钟）
 *   主设备（MCU）通过"设备地址"找到从设备（MPU6050），然后读写寄存器
 *   MPU6050 的 I2C 地址是 0x68
 */

#include "mpu6050.h"
#include "encoder.h"    /* 自动漂移补偿需要读编码器 */
#include "delay.h"
#include "ti_msp_dl_config.h"

/* ================================================================
 *  I2C 底层读写 — 和 MPU6050 芯片通信的基本操作
 * ================================================================ */

/* MPU6050 寄存器地址（芯片手册里的定义） */
#define MPU6050_ADDR         0x68   /* I2C 设备地址 */
#define MPU6050_PWR_MGMT_1   0x6B   /* 电源管理寄存器（复位/唤醒） */
#define MPU6050_SMPLRT_DIV   0x19   /* 采样率分频器 */
#define MPU6050_CONFIG       0x1A   /* 配置寄存器（低通滤波） */
#define MPU6050_GYRO_CONFIG  0x1B   /* 陀螺仪配置（量程选择） */
#define MPU6050_GYRO_XOUT_H  0x43   /* 陀螺仪 X 轴数据高字节 */

/**
 * @brief 向 MPU6050 的指定寄存器写入一个字节
 * @param reg  寄存器地址
 * @param data 要写入的数据
 */
static void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t txData[2] = {reg, data};

    /* 等待 I2C 总线空闲 */
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    /* 把数据填入发送缓冲区 */
    DL_I2C_fillControllerTXFIFO(MPU6050_INST, txData, 2);
    /* 发起 I2C 写传输：发 2 个字节（寄存器地址 + 数据） */
    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 2);
    /* 等待传输开始 */
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    /* 等待传输完成 */
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
}

/**
 * @brief 从 MPU6050 的指定寄存器读取一个字节
 * @param reg  寄存器地址
 * @return 读到的数据
 *
 * I2C 读操作需要两步：
 *   1. 先写寄存器地址（告诉 MPU6050 要读哪个寄存器）
 *   2. 再读数据（MPU6050 返回该寄存器的值）
 */
static uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t rxData;

    /* 第一步：写寄存器地址 */
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_fillControllerTXFIFO(MPU6050_INST, &reg, 1);
    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 1);
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));

    /* 第二步：读数据 */
    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_RX, 1);
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    rxData = DL_I2C_receiveControllerData(MPU6050_INST);

    return rxData;
}

/**
 * @brief 读取 Z 轴陀螺仪原始数据（16 位有符号整数）
 * @return 原始值（静止时应该接近 0，正/负表示旋转方向）
 *
 * 陀螺仪数据存在两个寄存器里：高字节和低字节，需要拼起来
 * 寄存器地址：GYRO_XOUT_H+4 和 GYRO_XOUT_H+5（Z 轴在 X 轴后面 4 个字节）
 */
static int16_t MPU6050_ReadGyroZ(void)
{
    uint8_t high = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H + 4);  /* 高字节 */
    uint8_t low  = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H + 5);  /* 低字节 */
    return (int16_t)((high << 8) | low);  /* 拼成 16 位有符号数 */
}

/**
 * @brief MPU6050 硬件初始化（配置寄存器）
 */
static void MPU6050_HardwareInit(void)
{
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x80);   /* 复位芯片 */
    delay_ms(100);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x00);   /* 唤醒（退出睡眠） */
    delay_ms(10);
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 9);       /* 采样率 = 1kHz/(9+1) = 100Hz */
    MPU6050_WriteReg(MPU6050_CONFIG, 0x03);         /* 低通滤波 ~43Hz（滤掉高频噪声） */
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x08);    /* 量程 ±500°/s，灵敏度 65.5 LSB/°/s */
}

/* ================================================================
 *  yaw 角计算 — 把陀螺仪的旋转速度积分成角度
 * ================================================================ */

/* 陀螺仪开关：0=没接（跳过所有 I2C 操作），1=接了 */
#define GYRO_ENABLE   1

/* 陀螺仪 Z 轴零偏（静止时读数不为 0 的那个偏差值）
 * 开机校准时测出，运行时自动修正 */
static float mpu6050_offset = 0.0f;

/* 累计 yaw 角度（度）— 就是小车从开机到现在总共转了多少度 */
volatile float mpu6050_yaw = 0.0f;

/* 校准时采样 500 次取平均（次数越多越准，但开机越慢） */
#define CALIB_SAMPLES  500

/* 自动漂移补偿相关变量 */
static uint8_t  auto_cal_enabled = 0;   /* 是否启用自动补偿 */
static int32_t  prev_enc_left  = 0;     /* 上次的左轮编码器值 */
static int32_t  prev_enc_right = 0;     /* 上次的右轮编码器值 */
static float    prev_yaw       = 0.0f;  /* 上次的 yaw 值 */

/**
 * @brief 初始化 MPU6050 + 开机零偏校准
 *
 * 校准原理：
 *   开机时小车静止不动，陀螺仪读数应该是 0
 *   但实际上会有个小偏差（零偏），采样 500 次取平均
 *   后面每次读数都减去这个零偏，就得到真实的旋转速度
 */
void MPU6050_Init(void)
{
#if GYRO_ENABLE
    MPU6050_HardwareInit();
    delay_ms(500);   /* 等 MPU6050 温度稳定（温度影响零偏） */

    /* 零偏校准：静止状态采样 500 次取平均 */
    int32_t sum = 0;
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        sum += MPU6050_ReadGyroZ();
        delay_ms(2);   /* 每 2ms 采样一次，500 次约 1 秒 */
    }
    mpu6050_offset = (float)sum / CALIB_SAMPLES;  /* 平均值 = 零偏 */
#else
    mpu6050_offset = 0.0f;
#endif
    mpu6050_yaw = 0.0f;
    auto_cal_enabled = 0;
}

void MPU6050_Reset(void)
{
    /* 把 yaw 清零（重新定义"朝向 0°"的方向） */
    mpu6050_yaw = 0.0f;
}

/**
 * @brief 使能运行时自动漂移补偿
 *
 * 调用时机：小车起步稳定后再调用（刚开机时不要调）
 *
 * 原理：
 *   如果编码器显示左右轮同速（小车在直走），但 yaw 在变化
 *   说明变化不是真的旋转，而是陀螺仪的零偏漂移
 *   这时自动修正零偏，让 yaw 稳定下来
 */
void MPU6050_EnableAutoCal(void)
{
    prev_enc_left  = encoder_left_cnt;
    prev_enc_right = encoder_right_cnt;
    prev_yaw       = mpu6050_yaw;
    auto_cal_enabled = 1;
}

/**
 * @brief 更新 yaw 角（在 10ms 定时中断中调用）
 * @param dt  采样周期（秒），通常为 0.01（10ms）
 *
 * 计算步骤：
 *   1. 读取陀螺仪原始值
 *   2. 减去零偏，除以灵敏度，得到旋转速度（°/s）
 *   3. 旋转速度 × 时间 = 角度变化量，累加到 yaw
 *   4. 如果启用了自动补偿，检查是否在漂移并修正
 */
void MPU6050_Update(float dt)
{
#if GYRO_ENABLE
    /* 第一步：读原始值 */
    int16_t raw = MPU6050_ReadGyroZ();

    /* 第二步：转换成 °/s
     * (raw - 零偏) / 灵敏度 = 实际旋转速度
     * 灵敏度 65.5 对应 ±500°/s 量程 */
    float omega = ((float)raw - mpu6050_offset) / 65.5f;

    /* 第三步：积分得角度
     * 角度 += 速度 × 时间（比如 100°/s × 0.01s = 1°） */
    mpu6050_yaw += omega * dt;

    /* 第四步：自动漂移补偿 */
    if (auto_cal_enabled) {
        /* 计算这 10ms 内左右轮各转了多少脉冲 */
        int32_t dl = encoder_left_cnt  - prev_enc_left;
        int32_t dr = encoder_right_cnt - prev_enc_right;
        prev_enc_left  = encoder_left_cnt;
        prev_enc_right = encoder_right_cnt;

        /* 左右轮脉冲差的绝对值 */
        int32_t diff = dl - dr;
        if (diff < 0) diff = -diff;

        /* 如果左右轮转速差不多（差值 < 3 脉冲），说明在直走
         * 直走时 yaw 不应该变，如果变了就是漂移 */
        if (diff < 3) {
            float yaw_change = mpu6050_yaw - prev_yaw;
            if (yaw_change > 0.2f || yaw_change < -0.2f) {
                /* 修正零偏：yaw_change/dt 是漂移的角速度
                 * 乘以 0.01 是修正系数（太大会振荡，太小修正慢） */
                mpu6050_offset += yaw_change / dt * 0.01f;
            }
        }
        prev_yaw = mpu6050_yaw;
    }
#else
    (void)dt;   /* 陀螺仪没接时，避免编译警告 */
#endif
}

float MPU6050_GetYaw(void)
{
    return mpu6050_yaw;
}
