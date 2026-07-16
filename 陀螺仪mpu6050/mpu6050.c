/**
 * @file mpu6050.c
 * @brief MPU6050 陀螺仪驱动 + yaw 角融合（合并版）
 *
 * 包含：
 *   1. MPU6050 I2C 底层读写
 *   2. 陀螺仪初始化 + 零偏校准
 *   3. yaw 角积分 + 运行时漂移补偿
 */

#include "mpu6050.h"
#include "encoder.h"
#include "delay.h"
#include "ti_msp_dl_config.h"

/* ================================================================
 *  MPU6050 I2C 底层读写
 * ================================================================ */

#define MPU6050_ADDR         0x68
#define MPU6050_PWR_MGMT_1   0x6B
#define MPU6050_SMPLRT_DIV   0x19
#define MPU6050_CONFIG       0x1A
#define MPU6050_GYRO_CONFIG  0x1B
#define MPU6050_GYRO_XOUT_H  0x43

static void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    uint8_t txData[2] = {reg, data};

    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_fillControllerTXFIFO(MPU6050_INST, txData, 2);
    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 2);
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
}

static uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t rxData;

    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    DL_I2C_fillControllerTXFIFO(MPU6050_INST, &reg, 1);
    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_TX, 1);
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));

    DL_I2C_startControllerTransfer(MPU6050_INST, MPU6050_ADDR,
                                    DL_I2C_CONTROLLER_DIRECTION_RX, 1);
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_BUSY_BUS));
    while (!(DL_I2C_getControllerStatus(MPU6050_INST) & DL_I2C_CONTROLLER_STATUS_IDLE));
    rxData = DL_I2C_receiveControllerData(MPU6050_INST);

    return rxData;
}

static int16_t MPU6050_ReadGyroZ(void)
{
    uint8_t high = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H + 4);
    uint8_t low  = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H + 5);
    return (int16_t)((high << 8) | low);
}

static void MPU6050_HardwareInit(void)
{
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x80);  /* 复位 */
    delay_ms(100);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x00);  /* 唤醒 */
    delay_ms(10);
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 9);      /* 采样率 = 1kHz/(9+1) = 100Hz */
    MPU6050_WriteReg(MPU6050_CONFIG, 0x03);        /* 低通滤波 ~43Hz */
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x08);   /* ±500°/s，灵敏度 65.5 LSB/°/s */
}

/* ================================================================
 *  陀螺仪 yaw 角融合
 * ================================================================ */

/* 陀螺仪开关：0=未接（跳过I2C），1=已接 */
#define GYRO_ENABLE   1

/* 陀螺仪 Z 轴零偏（开机校准 + 运行时自动修正） */
static float mpu6050_offset = 0.0f;

/* 累计 yaw 角度（度） */
volatile float mpu6050_yaw = 0.0f;

/* 校准采样数 */
#define CALIB_SAMPLES  500

/* 自动漂移补偿：编码器同速时修正零偏 */
static uint8_t  auto_cal_enabled = 0;
static int32_t  prev_enc_left  = 0;
static int32_t  prev_enc_right = 0;
static float    prev_yaw       = 0.0f;

void MPU6050_Init(void)
{
#if GYRO_ENABLE
    MPU6050_HardwareInit();
    delay_ms(500);  /* 等 MPU6050 温度稳定 */

    /* 零偏校准：静止状态采样 500 次取平均 */
    int32_t sum = 0;
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        sum += MPU6050_ReadGyroZ();
        delay_ms(2);
    }
    mpu6050_offset = (float)sum / CALIB_SAMPLES;
#else
    mpu6050_offset = 0.0f;
#endif
    mpu6050_yaw = 0.0f;
    auto_cal_enabled = 0;
}

void MPU6050_Reset(void)
{
    mpu6050_yaw = 0.0f;
}

/* 使能运行时自动漂移补偿（起步稳定后调用） */
void MPU6050_EnableAutoCal(void)
{
    prev_enc_left  = encoder_left_cnt;
    prev_enc_right = encoder_right_cnt;
    prev_yaw       = mpu6050_yaw;
    auto_cal_enabled = 1;
}

void MPU6050_Update(float dt)
{
#if GYRO_ENABLE
    int16_t raw = MPU6050_ReadGyroZ();
    float omega = ((float)raw - mpu6050_offset) / 65.5f;
    mpu6050_yaw += omega * dt;

    /* ---- 运行时自动漂移补偿 ---- */
    if (auto_cal_enabled) {
        int32_t dl = encoder_left_cnt  - prev_enc_left;
        int32_t dr = encoder_right_cnt - prev_enc_right;
        prev_enc_left  = encoder_left_cnt;
        prev_enc_right = encoder_right_cnt;

        int32_t diff = dl - dr;
        if (diff < 0) diff = -diff;

        /* 两轮同速（差值<3脉冲）= 直走 → yaw不该变 */
        if (diff < 3) {
            float yaw_change = mpu6050_yaw - prev_yaw;
            if (yaw_change > 0.2f || yaw_change < -0.2f) {
                mpu6050_offset += yaw_change / dt * 0.01f;
            }
        }
        prev_yaw = mpu6050_yaw;
    }
#else
    (void)dt;
#endif
}

float MPU6050_GetYaw(void)
{
    return mpu6050_yaw;
}
