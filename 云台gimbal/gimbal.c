/**
 * @file gimbal.c
 * @brief F32C 无刷电机二维云台驱动实现
 *
 * 这个文件包含三部分：
 *   1. 电机通信（通过 UART1 给 F32C 驱动板发指令）
 *   2. 视觉通信（通过 UART0 接收视觉模块的目标偏移）
 *   3. 视觉追踪（根据偏移自动调整云台朝向）
 */

#include "gimbal.h"
#include "ti_msp_dl_config.h"
#include <string.h>

/* ========================================================
 *  第一部分：电机通信（UART1 → F32C 驱动板）
 * ======================================================== */

/* 全局状态和配置 */
static Gimbal_Status g_status;    /* 云台当前状态（位置、使能等） */
static Gimbal_Config g_config;    /* 云台配置（限位、速度等） */

/* 电机 UART 接收缓冲区（中断里收数据，主循环里解析） */
static volatile uint8_t  motor_rx_buf[GIMBAL_RX_BUF_SIZE];
static volatile uint8_t  motor_rx_idx = 0;     /* 当前收到第几个字节 */
static volatile uint8_t  motor_rx_ready = 0;   /* 收到完整一帧的标志 */

/**
 * @brief 计算 BCC 校验值（异或校验）
 * @param data 数据
 * @param len  数据长度
 * @return BCC 值
 *
 * BCC 就是把所有字节逐个异或（XOR）
 * 发送方和接收方都算一遍，结果一样说明数据没传错
 */
static uint8_t calc_bcc(const uint8_t *data, uint8_t len)
{
    uint8_t bcc = 0;
    for (uint8_t i = 0; i < len; i++)
        bcc ^= data[i];
    return bcc;
}

/**
 * @brief 通过 UART 发送一帧数据
 */
static void motor_send(const uint8_t *frame, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        DL_UART_transmitDataBlocking(MOTOR_INST, frame[i]);
}

/**
 * @brief 使能指定电机
 * @param id 电机编号（0x01=电机1，0x02=电机2）
 */
static void motor_enable(uint8_t id)
{
    uint8_t f[5] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_ENABLE, 0, GIMBAL_FRAME_TAIL};
    f[3] = calc_bcc(f, 3);   /* 计算校验值，填入倒数第二个字节 */
    motor_send(f, 5);
}

/**
 * @brief 设置电机工作模式
 * @param id   电机编号
 * @param mode 模式（GIMBAL_MODE_POS=单圈位置模式）
 */
static void motor_set_mode(uint8_t id, uint16_t mode)
{
    uint8_t f[7] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_MODE,
                    (uint8_t)(mode >> 8), (uint8_t)mode,   /* 16 位数据，高字节在前 */
                    0, GIMBAL_FRAME_TAIL};
    f[5] = calc_bcc(f, 5);
    motor_send(f, 7);
}

/**
 * @brief 设置电机运行速度
 */
static void motor_set_speed(uint8_t id, int16_t spd)
{
    uint8_t f[7] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_SPEED,
                    (uint8_t)(spd >> 8), (uint8_t)spd,
                    0, GIMBAL_FRAME_TAIL};
    f[5] = calc_bcc(f, 5);
    motor_send(f, 7);
}

/**
 * @brief 设置电机目标位置
 * @param id  电机编号
 * @param pos 目标位置（0.1° 为单位，32 位有符号）
 */
static void motor_set_pos(uint8_t id, int32_t pos)
{
    uint8_t f[9] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_POS,
                    (uint8_t)(pos >> 24), (uint8_t)(pos >> 16),   /* 32 位数据 */
                    (uint8_t)(pos >> 8),  (uint8_t)pos,
                    0, GIMBAL_FRAME_TAIL};
    f[7] = calc_bcc(f, 7);
    motor_send(f, 9);
}

/**
 * @brief 查询电机当前位置
 */
static void motor_query_pos(uint8_t id)
{
    uint8_t f[6] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_QUERY, 0x01, 0, GIMBAL_FRAME_TAIL};
    f[4] = calc_bcc(f, 4);
    motor_send(f, 6);
}

/**
 * @brief 解析电机返回的位置数据
 *
 * 电机返回格式：[帧头] [ID] [CMD] [数据4字节] [BCC] [帧尾] = 共 9 字节
 * 解析步骤：找帧头 → 检查帧尾 → 校验 BCC → 提取数据
 */
static void parse_motor_feedback(void)
{
    if (!motor_rx_ready) return;
    motor_rx_ready = 0;

    /* 找帧头 0x7A */
    uint8_t start = 0;
    for (uint8_t i = 0; i < motor_rx_idx; i++) {
        if (motor_rx_buf[i] == GIMBAL_FRAME_HEAD) { start = i; break; }
    }

    /* 检查数据长度是否够（至少 9 字节） */
    if (motor_rx_idx - start < 9) return;
    /* 检查帧尾 */
    if (motor_rx_buf[start + 8] != GIMBAL_FRAME_TAIL) return;

    /* 校验 BCC */
    uint8_t bcc = 0;
    for (uint8_t i = start; i < start + 7; i++) bcc ^= motor_rx_buf[i];
    if (bcc != motor_rx_buf[start + 7]) return;   /* 校验失败，丢弃 */

    /* 提取电机 ID 和位置数据 */
    uint8_t id = motor_rx_buf[start + 1];
    int32_t data = ((int32_t)motor_rx_buf[start + 3] << 24) |
                   ((int32_t)motor_rx_buf[start + 4] << 16) |
                   ((int32_t)motor_rx_buf[start + 5] << 8)  |
                   ((int32_t)motor_rx_buf[start + 6]);

    /* 根据 ID 存入对应轴 */
    if (id == 0x01) {
        g_status.actual[GIMBAL_AXIS_PITCH] = data;
        g_status.actual_deg[GIMBAL_AXIS_PITCH] = (float)data * GIMBAL_UNIT_TO_DEG;
    } else if (id == 0x02) {
        g_status.actual[GIMBAL_AXIS_YAW] = data;
        g_status.actual_deg[GIMBAL_AXIS_YAW] = (float)data * GIMBAL_UNIT_TO_DEG;
    }

    motor_rx_idx = 0;   /* 清空缓冲区，准备收下一帧 */
}

/* ========================================================
 *  第二部分：视觉通信（UART0 ← 视觉模块）
 * ======================================================== */

/* 视觉接收缓冲区 */
static volatile uint8_t  vis_rx_buf[VISION_RX_BUF_SIZE];
static volatile uint8_t  vis_rx_idx = 0;
static volatile uint8_t  vis_rx_ready = 0;

/* 视觉数据（中断里写，主循环里读） */
static volatile float    vis_dx = 0.0f;       /* 水平偏差 (mm) */
static volatile float    vis_dy = 0.0f;       /* 垂直偏差 (mm) */
static volatile uint8_t  vis_new_data = 0;    /* 有新数据的标志 */
static volatile uint32_t vis_last_tick = 0;   /* 最后收到数据的时间 */

/* 调试计数器 */
static volatile uint32_t vis_parse_fail = 0;   /* 解析失败次数 */
static volatile uint32_t vis_irq_cnt = 0;      /* 中断触发次数 */
static volatile uint32_t vis_parse_cnt = 0;    /* 解析成功次数 */

/* 低通滤波后的偏差值 */
static float vis_dx_filtered = 0.0f;
static float vis_dy_filtered = 0.0f;
static uint8_t vis_first_run = 1;   /* 第一次运行标志 */

/**
 * @brief 手动解析浮点数（不用标准库的 atof，因为嵌入式环境可能没有）
 * @param buf 字符串缓冲区
 * @param len 字符串长度
 * @return 解析出的浮点数
 *
 * 支持格式："-12.34"、"56.7"、"89" 等
 */
static float my_atof(const uint8_t *buf, uint8_t len)
{
    float result = 0.0f;
    float sign = 1.0f;
    uint8_t i = 0;
    uint16_t frac_div = 1;   /* 小数除数（用 uint16_t 避免溢出） */

    /* 处理符号 */
    if (i < len && buf[i] == '-') { sign = -1.0f; i++; }
    else if (i < len && buf[i] == '+') { i++; }

    /* 解析整数部分 */
    while (i < len && buf[i] >= '0' && buf[i] <= '9') {
        result = result * 10.0f + (float)(buf[i] - '0');
        i++;
    }

    /* 解析小数部分（如果有小数点） */
    if (i < len && buf[i] == '.') {
        i++;
        while (i < len && buf[i] >= '0' && buf[i] <= '9') {
            result = result * 10.0f + (float)(buf[i] - '0');
            frac_div *= 10;
            i++;
        }
        result /= (float)frac_div;   /* 把整数部分变成小数 */
    }

    return result * sign;
}

/**
 * @brief 解析视觉帧 "$DX,DY"
 * @return 1=解析成功，0=解析失败
 */
static uint8_t parse_vision_frame(void)
{
    uint8_t len = vis_rx_idx;

    /* 找帧头 '$' */
    uint8_t start = 0xFF;
    for (uint8_t i = 0; i < len; i++) {
        if (vis_rx_buf[i] == '$') { start = i; break; }
    }
    if (start == 0xFF) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 找逗号 ','（分隔 DX 和 DY） */
    uint8_t comma = 0xFF;
    for (uint8_t i = start + 1; i < len; i++) {
        if (vis_rx_buf[i] == ',') { comma = i; break; }
    }
    if (comma == 0xFF) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 检查 DX 和 DY 的长度 */
    uint8_t dx_len = comma - start - 1;
    if (dx_len == 0 || dx_len > 10) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    uint8_t dy_len = len - comma - 1;
    if (dy_len == 0 || dy_len > 10) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 解析 DX 和 DY */
    vis_dx = my_atof(&vis_rx_buf[start + 1], dx_len);
    vis_dy = my_atof(&vis_rx_buf[comma + 1], dy_len);
    vis_new_data = 1;
    vis_parse_cnt++;

    vis_rx_idx = 0;   /* 清空缓冲区 */
    return 1;
}

/**
 * @brief 限幅函数：把值限制在 [min, max] 范围内
 */
static float clamp_f(float val, float min, float max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/* ========================================================
 *  第三部分：公共接口 — 电机控制
 * ======================================================== */

void Gimbal_Init(void)
{
    /* 使用默认配置初始化 */
    Gimbal_Config cfg;
    cfg.speed     = GIMBAL_DEFAULT_SPEED;
    cfg.yaw_min   = GIMBAL_YAW_MIN_DEG;
    cfg.yaw_max   = GIMBAL_YAW_MAX_DEG;
    cfg.pitch_min = GIMBAL_PITCH_MIN_DEG;
    cfg.pitch_max = GIMBAL_PITCH_MAX_DEG;
    cfg.deadzone  = GIMBAL_DEADZONE;
    Gimbal_InitWithConfig(&cfg);
}

void Gimbal_InitWithConfig(const Gimbal_Config *cfg)
{
    g_config = *cfg;
    memset(&g_status, 0, sizeof(g_status));

    /* 清空接收缓冲区 */
    motor_rx_idx = 0;
    motor_rx_ready = 0;
    vis_rx_idx = 0;
    vis_rx_ready = 0;
    vis_dx = 0;
    vis_dy = 0;
    vis_new_data = 0;
    vis_first_run = 1;

    /* 等 1.5 秒让电机驱动板上电稳定 */
    delay_cycles((CPUCLK_FREQ / 1000) * 1500);

    /* 依次使能两个电机、设置模式和速度
     * 每条指令之间等 10ms，让驱动板有时间处理 */
    motor_enable(0x01);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_enable(0x02);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_mode(0x01, GIMBAL_MODE_POS);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_mode(0x02, GIMBAL_MODE_POS);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_speed(0x01, g_config.speed);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_speed(0x02, g_config.speed);  delay_cycles((CPUCLK_FREQ / 1000) * 10);

    g_status.enabled = 1;
    g_status.ready = 1;
}

/**
 * @brief 主循环更新：下发目标位置 + 查询实际位置
 *
 * 每次调用做 4 件事（每件之间等 5ms 让总线完成）：
 *   1. 给电机 1（俯仰）发目标位置
 *   2. 给电机 2（偏航）发目标位置
 *   3. 查询电机 1 实际位置
 *   4. 查询电机 2 实际位置
 */
void Gimbal_Update(void)
{
    motor_set_pos(0x01, g_status.target[GIMBAL_AXIS_PITCH]);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);
    motor_set_pos(0x02, g_status.target[GIMBAL_AXIS_YAW]);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);

    motor_query_pos(0x01);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);
    motor_query_pos(0x02);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);

    parse_motor_feedback();
}

void Gimbal_SetAngle(uint8_t axis, float deg)
{
    if (axis >= GIMBAL_AXIS_NUM) return;

    /* 根据轴选择对应的限位范围 */
    float min_deg = (axis == GIMBAL_AXIS_YAW) ? g_config.yaw_min : g_config.pitch_min;
    float max_deg = (axis == GIMBAL_AXIS_YAW) ? g_config.yaw_max : g_config.pitch_max;
    /* 限幅（不能超出机械范围） */
    deg = clamp_f(deg, min_deg, max_deg);

    /* 角度 → 内部单位（乘以 10） */
    g_status.target[axis] = (int32_t)(deg * GIMBAL_DEG_TO_UNIT);
}

void Gimbal_AdjustYaw(float delta_deg)
{
    /* 在当前目标的基础上微调 */
    float cur = (float)g_status.target[GIMBAL_AXIS_YAW] * GIMBAL_UNIT_TO_DEG;
    Gimbal_SetAngle(GIMBAL_AXIS_YAW, cur + delta_deg);
}

void Gimbal_AdjustPitch(float delta_deg)
{
    float cur = (float)g_status.target[GIMBAL_AXIS_PITCH] * GIMBAL_UNIT_TO_DEG;
    Gimbal_SetAngle(GIMBAL_AXIS_PITCH, cur + delta_deg);
}

void Gimbal_SetTargetRaw(uint8_t axis, int32_t pos)
{
    if (axis >= GIMBAL_AXIS_NUM) return;
    g_status.target[axis] = pos;
}

const Gimbal_Status* Gimbal_GetStatus(void)
{
    return &g_status;
}

float Gimbal_GetAngle(uint8_t axis)
{
    if (axis >= GIMBAL_AXIS_NUM) return 0.0f;
    return g_status.actual_deg[axis];
}

uint8_t Gimbal_AtTarget(uint8_t axis)
{
    if (axis >= GIMBAL_AXIS_NUM) return 0;
    int32_t err = g_status.target[axis] - g_status.actual[axis];
    if (err < 0) err = -err;
    return (err <= g_config.deadzone) ? 1 : 0;
}

void Gimbal_Stop(void)
{
    /* 让电机停在当前位置（把目标设为实际位置） */
    motor_set_pos(0x01, g_status.actual[GIMBAL_AXIS_PITCH]);
    motor_set_pos(0x02, g_status.actual[GIMBAL_AXIS_YAW]);
    g_status.target[GIMBAL_AXIS_PITCH] = g_status.actual[GIMBAL_AXIS_PITCH];
    g_status.target[GIMBAL_AXIS_YAW]   = g_status.actual[GIMBAL_AXIS_YAW];
}

/* ========================================================
 *  第四部分：视觉追踪
 * ======================================================== */

/**
 * @brief 处理视觉数据，自动调整云台朝向
 * @return 1=处理了新数据，0=没有新数据
 *
 * 处理流程：
 *   1. 读取视觉模块发来的偏差值（mm）
 *   2. 死区过滤（偏差太小就不动）
 *   3. 低通滤波（平滑掉抖动）
 *   4. 用比例控制把偏差转换成角度增量
 *   5. 调整云台朝向
 */
uint8_t Gimbal_VisionProcess(void)
{
    if (!vis_new_data) return 0;
    vis_new_data = 0;

    float dx = vis_dx;   /* 水平偏差 (mm) */
    float dy = vis_dy;   /* 垂直偏差 (mm) */

    /* 死区过滤：偏差太小就不调整（避免在目标附近抖动） */
    if (dx > -VISION_DEADZONE_MM && dx < VISION_DEADZONE_MM) dx = 0.0f;
    if (dy > -VISION_DEADZONE_MM && dy < VISION_DEADZONE_MM) dy = 0.0f;

    /* 低通滤波（EMA 指数移动平均）
     * 公式：新值 = α × 测量值 + (1-α) × 旧值
     * α=0.8 时，新数据权重 80%，旧数据权重 20%，效果比较平滑 */
    if (vis_first_run) {
        vis_dx_filtered = dx;
        vis_dy_filtered = dy;
        vis_first_run = 0;
    } else {
        vis_dx_filtered = VISION_ALPHA * dx + (1.0f - VISION_ALPHA) * vis_dx_filtered;
        vis_dy_filtered = VISION_ALPHA * dy + (1.0f - VISION_ALPHA) * vis_dy_filtered;
    }

    /* 比例控制：偏差(mm) × 系数 = 角度增量(°)
     * 比如偏差 10mm，系数 0.1 → 角度增量 1° */
    float delta_yaw   = vis_dx_filtered * VISION_KP_YAW;
    float delta_pitch = vis_dy_filtered * VISION_KP_PITCH;

    /* 应用调整 */
    Gimbal_AdjustYaw(delta_yaw);
    Gimbal_AdjustPitch(delta_pitch);

    return 1;
}

uint8_t Gimbal_VisionGetOffset(float *dx, float *dy)
{
    *dx = vis_dx;
    *dy = vis_dy;
    return (vis_last_tick > 0) ? 1 : 0;
}

uint8_t Gimbal_VisionOnline(void)
{
    return (vis_last_tick > 0) ? 1 : 0;
}

uint32_t Gimbal_VisionGetIRQCount(void)   { return vis_irq_cnt; }
uint32_t Gimbal_VisionGetParseCount(void) { return vis_parse_cnt; }
uint32_t Gimbal_VisionGetParseFail(void)  { return vis_parse_fail; }

/* ========================================================
 *  第五部分：中断处理
 * ======================================================== */

/**
 * @brief 电机 UART 中断处理（在 UART1 中断中调用）
 *
 * 每收到一个字节就存入缓冲区
 * 收满 9 字节（一帧的长度）后置标志位
 */
void Gimbal_MotorIRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(MOTOR_INST))
    {
    case DL_UART_IIDX_RX:
        if (motor_rx_idx < GIMBAL_RX_BUF_SIZE)
            motor_rx_buf[motor_rx_idx++] = (uint8_t)DL_UART_receiveData(MOTOR_INST);
        if (motor_rx_idx >= 9) motor_rx_ready = 1;   /* 收满一帧 */
        break;
    default:
        break;
    }
}

/**
 * @brief 视觉 UART 中断处理（在 UART0 中断中调用）
 *
 * 收到换行符（\r 或 \n）表示一帧结束，触发解析
 */
void Gimbal_VisionIRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(VISION_INST))
    {
    case DL_UART_IIDX_RX:
    {
        uint8_t ch = (uint8_t)DL_UART_receiveData(VISION_INST);
        vis_irq_cnt++;

        /* 收到换行符 → 一帧结束，解析 */
        if (ch == 0x0A || ch == 0x0D) {
            if (vis_rx_idx > 0) {
                vis_rx_ready = 1;
                parse_vision_frame();
                vis_last_tick++;
            }
            vis_rx_idx = 0;
        }
        /* 兼容字面 "\n"（反斜杠+n）的情况 */
        else if (ch == 'n' && vis_rx_idx > 0 &&
                 vis_rx_buf[vis_rx_idx - 1] == '\\') {
            vis_rx_idx--;   /* 去掉前面的 '\' */
            vis_rx_ready = 1;
            parse_vision_frame();
            vis_last_tick++;
            vis_rx_idx = 0;
        }
        else {
            /* 普通字符，存入缓冲区 */
            if (vis_rx_idx < VISION_RX_BUF_SIZE - 1)
                vis_rx_buf[vis_rx_idx++] = ch;
            else
                vis_rx_idx = 0;   /* 缓冲区满了，清空重来 */
        }
        break;
    }
    default:
        break;
    }
}
