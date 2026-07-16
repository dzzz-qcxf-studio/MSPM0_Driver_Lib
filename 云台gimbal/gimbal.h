/**
 * @file gimbal.h
 * @brief F32C 无刷电机二维云台驱动模块
 *
 * 硬件：天猛星 MSPM0G3507 + F32C 无刷电机驱动板 ×2
 * 电机通信：UART1 (PB4-TX / PB5-RX)，F32C 自定义协议，BCC 校验
 * 视觉通信：UART0 (PA8-RX / PA9-TX)，接收 "$DX,DY\n"
 *
 * 机械结构：
 *   电机1 = 俯仰 (tilt/pitch)，竖直面旋转
 *   电机2 = 偏航 (yaw/pan)，   水平面旋转
 *
 * 用法：
 *   1. SysConfig 配置 UART1 (MOTOR, 115200) + UART0 (VISION, 115200)
 *   2. 调用 Gimbal_Init()
 *   3. 主循环调用 Gimbal_Update() + Gimbal_VisionProcess()
 *   4. UART0 中断调用 Gimbal_VisionIRQHandler()
 *   5. UART1 中断调用 Gimbal_MotorIRQHandler()
 */

#ifndef __GIMBAL_H
#define __GIMBAL_H

#include <stdint.h>

/* ========== 轴定义 ========== */
#define GIMBAL_AXIS_YAW     0   /* 偏航（水平） */
#define GIMBAL_AXIS_PITCH   1   /* 俯仰（垂直） */
#define GIMBAL_AXIS_NUM     2

/* ========== F32C 协议常量 ========== */
#define GIMBAL_FRAME_HEAD   0x7A
#define GIMBAL_FRAME_TAIL   0x7B
#define GIMBAL_CMD_ENABLE   0x06
#define GIMBAL_CMD_MODE     0x00
#define GIMBAL_CMD_SPEED    0x01
#define GIMBAL_CMD_POS      0x02
#define GIMBAL_CMD_QUERY    0x0E
#define GIMBAL_MODE_POS     0x01   /* 单圈位置模式 */

/* ========== 角度单位 ========== */
#define GIMBAL_DEG_TO_UNIT  10.0f
#define GIMBAL_UNIT_TO_DEG  0.1f

/* ========== 默认配置 ========== */
#define GIMBAL_DEFAULT_SPEED      50    /* 默认运行速度 */
#define GIMBAL_RX_BUF_SIZE        16    /* 接收缓冲区大小 */

/* ========== 角度限位（单位：°）========== */
#define GIMBAL_YAW_MIN_DEG    (-45.0f)
#define GIMBAL_YAW_MAX_DEG    ( 45.0f)
#define GIMBAL_PITCH_MIN_DEG  (-30.0f)
#define GIMBAL_PITCH_MAX_DEG    ( 30.0f)

/* ========== 误差阈值（单位：0.1°）========== */
#define GIMBAL_DEADZONE       2     /* 死区：±0.2° 内不动作 */

/* ========== 视觉参数 ========== */
#define VISION_DEADZONE_MM   1.0f   /* 死区：±1mm 内不动作 */
#define VISION_KP_YAW        0.1f   /* 偏航比例系数 (°/mm) */
#define VISION_KP_PITCH      0.1f   /* 俯仰比例系数 (°/mm) */
#define VISION_ALPHA         0.8f   /* 低通滤波系数 (0~1) */
#define VISION_RX_BUF_SIZE   32     /* 视觉接收缓冲区大小 */

/* ========== 配置结构体 ========== */
typedef struct {
    int16_t  speed;               /* 运行速度 */
    float    yaw_min;             /* 偏航限位下限 (°) */
    float    yaw_max;             /* 偏航限位上限 (°) */
    float    pitch_min;           /* 俯仰限位下限 (°) */
    float    pitch_max;           /* 俯仰限位上限 (°) */
    int16_t  deadzone;            /* 死区阈值 (0.1°) */
} Gimbal_Config;

/* ========== 状态结构体 ========== */
typedef struct {
    int32_t  target[GIMBAL_AXIS_NUM];   /* 目标位置 (0.1°) */
    int32_t  actual[GIMBAL_AXIS_NUM];   /* 实际位置 (0.1°) */
    float    actual_deg[GIMBAL_AXIS_NUM]; /* 实际位置 (°) */
    uint8_t  enabled;                    /* 电机已使能 */
    uint8_t  ready;                      /* 通信就绪 */
} Gimbal_Status;

/* ========== 外部接口 ========== */
void Gimbal_Init(void);
void Gimbal_InitWithConfig(const Gimbal_Config *cfg);
void Gimbal_Update(void);
void Gimbal_SetAngle(uint8_t axis, float deg);
void Gimbal_AdjustYaw(float delta_deg);
void Gimbal_AdjustPitch(float delta_deg);
void Gimbal_SetTargetRaw(uint8_t axis, int32_t pos);
const Gimbal_Status* Gimbal_GetStatus(void);
float Gimbal_GetAngle(uint8_t axis);
uint8_t Gimbal_AtTarget(uint8_t axis);
void Gimbal_Stop(void);

/* ========== 中断处理 ========== */
void Gimbal_MotorIRQHandler(void);
void Gimbal_VisionIRQHandler(void);

/* ========== 视觉接口 ========== */
uint8_t Gimbal_VisionProcess(void);
uint8_t Gimbal_VisionGetOffset(float *dx, float *dy);
uint8_t Gimbal_VisionOnline(void);
uint32_t Gimbal_VisionGetParseFail(void);
uint32_t Gimbal_VisionGetIRQCount(void);
uint32_t Gimbal_VisionGetParseCount(void);

#endif /* __GIMBAL_H */
