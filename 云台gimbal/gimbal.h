/**
 * @file gimbal.h
 * @brief F32C 无刷电机二维云台驱动 — 控制摄像头朝向
 *
 * 云台是啥？
 *   一个可以两个方向旋转的平台，装上摄像头后可以自动追踪目标
 *   两个轴：偏航(yaw)=左右转，俯仰(pitch)=上下转
 *
 * 硬件组成：
 *   MSPM0G3507 主控 + F32C 无刷电机驱动板 ×2 + 视觉模块
 *
 * 通信方式：
 *   UART1 (PB4-TX/PB5-RX) → 控制电机驱动板（发位置指令）
 *   UART0 (PA8-RX/PA9-TX) → 接收视觉模块的目标偏移数据
 *
 * 电机通信协议：
 *   帧格式：[帧头 0x7A] [电机ID] [命令] [数据...] [校验BCC] [帧尾 0x7B]
 *   BCC = 前面所有字节的异或值
 *
 * 视觉通信协议：
 *   帧格式：$DX,DY\n
 *   DX = 水平像素偏移（正=目标在右边）
 *   DY = 垂直像素偏移（正=目标在上边）
 *
 * 用法：
 *   1. SysConfig 配置 UART1 (115200) + UART0 (115200)
 *   2. Gimbal_Init() 初始化
 *   3. 主循环调 Gimbal_Update() + Gimbal_VisionProcess()
 *   4. UART 中断里调 Gimbal_MotorIRQHandler() + Gimbal_VisionIRQHandler()
 */

#ifndef __GIMBAL_H
#define __GIMBAL_H

#include <stdint.h>

/* ---- 轴定义 ---- */
#define GIMBAL_AXIS_YAW     0   /* 偏航（水平旋转） */
#define GIMBAL_AXIS_PITCH   1   /* 俯仰（垂直旋转） */
#define GIMBAL_AXIS_NUM     2   /* 共 2 个轴 */

/* ---- F32C 协议常量 ---- */
#define GIMBAL_FRAME_HEAD   0x7A   /* 帧头标识 */
#define GIMBAL_FRAME_TAIL   0x7B   /* 帧尾标识 */
#define GIMBAL_CMD_ENABLE   0x06   /* 使能电机命令 */
#define GIMBAL_CMD_MODE     0x00   /* 设置模式命令 */
#define GIMBAL_CMD_SPEED    0x01   /* 设置速度命令 */
#define GIMBAL_CMD_POS      0x02   /* 设置位置命令 */
#define GIMBAL_CMD_QUERY    0x0E   /* 查询位置命令 */
#define GIMBAL_MODE_POS     0x01   /* 单圈位置模式 */

/* ---- 角度单位换算 ----
 * F32C 用 0.1° 为单位，所以 10 个单位 = 1° */
#define GIMBAL_DEG_TO_UNIT  10.0f    /* 角度(°) → 单位：乘以 10 */
#define GIMBAL_UNIT_TO_DEG  0.1f     /* 单位 → 角度(°)：乘以 0.1 */

/* ---- 默认配置 ---- */
#define GIMBAL_DEFAULT_SPEED      50    /* 默认运行速度 */
#define GIMBAL_RX_BUF_SIZE        16    /* 电机反馈接收缓冲区大小 */

/* ---- 角度限位（防止转过头撞坏机械结构） ---- */
#define GIMBAL_YAW_MIN_DEG    (-45.0f)   /* 偏航最小角度 */
#define GIMBAL_YAW_MAX_DEG    ( 45.0f)   /* 偏航最大角度 */
#define GIMBAL_PITCH_MIN_DEG  (-30.0f)   /* 俯仰最小角度 */
#define GIMBAL_PITCH_MAX_DEG    ( 30.0f)  /* 俯仰最大角度 */

/* ---- 误差阈值 ---- */
#define GIMBAL_DEADZONE       2     /* 死区：误差在 ±0.2° 内不动作（避免抖动） */

/* ---- 视觉参数 ---- */
#define VISION_DEADZONE_MM   1.0f   /* 视觉死区：±1mm 内不动作 */
#define VISION_KP_YAW        0.1f   /* 偏航比例系数（mm → °的转换比例） */
#define VISION_KP_PITCH      0.1f   /* 俯仰比例系数 */
#define VISION_ALPHA         0.8f   /* 低通滤波系数（0~1，越大越平滑） */
#define VISION_RX_BUF_SIZE   32     /* 视觉接收缓冲区大小 */

/* ---- 配置结构体 ---- */
typedef struct {
    int16_t  speed;               /* 运行速度 */
    float    yaw_min;             /* 偏航限位下限 (°) */
    float    yaw_max;             /* 偏航限位上限 (°) */
    float    pitch_min;           /* 俯仰限位下限 (°) */
    float    pitch_max;           /* 俯仰限位上限 (°) */
    int16_t  deadzone;            /* 死区阈值 (0.1°) */
} Gimbal_Config;

/* ---- 状态结构体 ---- */
typedef struct {
    int32_t  target[GIMBAL_AXIS_NUM];     /* 目标位置 (0.1°) */
    int32_t  actual[GIMBAL_AXIS_NUM];     /* 实际位置 (0.1°) */
    float    actual_deg[GIMBAL_AXIS_NUM]; /* 实际位置 (°) */
    uint8_t  enabled;                      /* 电机已使能 */
    uint8_t  ready;                        /* 通信就绪 */
} Gimbal_Status;

/* ---- 公共接口 ---- */
void Gimbal_Init(void);                            /* 初始化（使用默认配置） */
void Gimbal_InitWithConfig(const Gimbal_Config *cfg); /* 初始化（自定义配置） */
void Gimbal_Update(void);                          /* 主循环调用：下发目标+查询位置 */
void Gimbal_SetAngle(uint8_t axis, float deg);     /* 设置目标角度(°) */
void Gimbal_AdjustYaw(float delta_deg);            /* 偏航微调（相对当前目标） */
void Gimbal_AdjustPitch(float delta_deg);          /* 俯仰微调 */
void Gimbal_SetTargetRaw(uint8_t axis, int32_t pos); /* 设置原始目标值(0.1°) */
const Gimbal_Status* Gimbal_GetStatus(void);       /* 获取状态 */
float Gimbal_GetAngle(uint8_t axis);               /* 获取实际角度(°) */
uint8_t Gimbal_AtTarget(uint8_t axis);             /* 是否到达目标 */
void Gimbal_Stop(void);                            /* 停在当前位置 */

/* ---- 中断处理 ---- */
void Gimbal_MotorIRQHandler(void);    /* 电机 UART 中断中调用 */
void Gimbal_VisionIRQHandler(void);   /* 视觉 UART 中断中调用 */

/* ---- 视觉接口 ---- */
uint8_t  Gimbal_VisionProcess(void);           /* 处理视觉数据，调整云台 */
uint8_t  Gimbal_VisionGetOffset(float *dx, float *dy); /* 获取视觉偏移 */
uint8_t  Gimbal_VisionOnline(void);            /* 视觉模块是否在线 */
uint32_t Gimbal_VisionGetParseFail(void);      /* 解析失败次数（调试用） */
uint32_t Gimbal_VisionGetIRQCount(void);       /* 中断次数（调试用） */
uint32_t Gimbal_VisionGetParseCount(void);     /* 解析成功次数（调试用） */

#endif
