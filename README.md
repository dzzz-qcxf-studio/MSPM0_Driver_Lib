# MSPM0 器件驱动库

基于天猛星 MSPM0G3507 的模块化驱动库，从实际跑通的项目中提取。

## 目录结构

```
MSPM0_Driver_Lib/
├── 陀螺仪mpu6050/      # MPU6050 陀螺仪 (I2C + yaw角融合)
├── 编码器encoder/      # 编码器 (GPIO中断)
├── 电机motor/          # 直流电机 (TB6612 + PWM)
├── 云台gimbal/         # F32C 无刷云台 (UART)
├── 红外循迹ir_sensor/  # 8路红外循迹 (GPIO)
├── PID控制器pid/       # PID 控制器
├── 显示屏oled/         # OLED 显示 (软件I2C)
├── 蜂鸣器buzzer/       # 蜂鸣器 (GPIO)
├── 延迟函数delay/      # 延迟函数
└── 板级配置board/      # 板级配置
```

## 使用方法

1. 将需要的模块文件夹复制到你的 CCS 工程目录
2. 在 SysConfig 中配置对应的外设 (I2C/UART/PWM/GPIO)
3. 在 `main.c` 中 `#include "xxx.h"` 并调用初始化函数

## 依赖关系

```
陀螺仪mpu6050  → 编码器encoder, 延迟函数delay
编码器encoder  → (SysConfig GPIO中断)
电机motor      → 编码器encoder, PID控制器pid, 陀螺仪mpu6050
云台gimbal     → (SysConfig UART)
红外循迹ir_sensor → (SysConfig GPIO)
PID控制器pid   → (无依赖)
显示屏oled     → 延迟函数delay
蜂鸣器buzzer   → 延迟函数delay
延迟函数delay  → ti_msp_dl_config
```

## 硬件引脚

详见各模块 `.h` 文件中的引脚定义，需在 SysConfig 中配置对应的 `$name` 宏。
