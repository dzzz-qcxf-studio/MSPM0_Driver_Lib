/**
 * @file gimbal.c
 * @brief F32C 无刷电机二维云台驱动实现
 *
 * 电机通信协议 (UART1)：
 *   帧格式：[0x7A] [ID] [CMD] [DATA...] [BCC] [0x7B]
 *   BCC = 所有前面字节异或
 *
 * 视觉通信协议 (UART0)：
 *   帧格式：$DX,DY\n
 *   DX = 水平像素偏移（正=目标在中心右边）
 *   DY = 垂直像素偏移（正=目标在中心上边）
 */

#include "gimbal.h"
#include "ti_msp_dl_config.h"
#include <string.h>

/* ========================================================
 *  电机通信部分（UART1 → F32C 驱动板）
 * ======================================================== */

static Gimbal_Status g_status;
static Gimbal_Config g_config;

/* 电机 UART 接收缓冲 */
static volatile uint8_t  motor_rx_buf[GIMBAL_RX_BUF_SIZE];
static volatile uint8_t  motor_rx_idx = 0;
static volatile uint8_t  motor_rx_ready = 0;

/* ========== BCC 校验 ========== */
static uint8_t calc_bcc(const uint8_t *data, uint8_t len)
{
    uint8_t bcc = 0;
    for (uint8_t i = 0; i < len; i++)
        bcc ^= data[i];
    return bcc;
}

/* ========== 发送一帧 ========== */
static void motor_send(const uint8_t *frame, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        DL_UART_transmitDataBlocking(MOTOR_INST, frame[i]);
}

/* ========== 使能电机 ========== */
static void motor_enable(uint8_t id)
{
    uint8_t f[5] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_ENABLE, 0, GIMBAL_FRAME_TAIL};
    f[3] = calc_bcc(f, 3);
    motor_send(f, 5);
}

/* ========== 设置模式（单圈位置模式）========== */
static void motor_set_mode(uint8_t id, uint16_t mode)
{
    uint8_t f[7] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_MODE,
                    (uint8_t)(mode >> 8), (uint8_t)mode,
                    0, GIMBAL_FRAME_TAIL};
    f[5] = calc_bcc(f, 5);
    motor_send(f, 7);
}

/* ========== 设置速度 ========== */
static void motor_set_speed(uint8_t id, int16_t spd)
{
    uint8_t f[7] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_SPEED,
                    (uint8_t)(spd >> 8), (uint8_t)spd,
                    0, GIMBAL_FRAME_TAIL};
    f[5] = calc_bcc(f, 5);
    motor_send(f, 7);
}

/* ========== 设置目标位置 ========== */
static void motor_set_pos(uint8_t id, int32_t pos)
{
    uint8_t f[9] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_POS,
                    (uint8_t)(pos >> 24), (uint8_t)(pos >> 16),
                    (uint8_t)(pos >> 8),  (uint8_t)pos,
                    0, GIMBAL_FRAME_TAIL};
    f[7] = calc_bcc(f, 7);
    motor_send(f, 9);
}

/* ========== 查询位置 ========== */
static void motor_query_pos(uint8_t id)
{
    uint8_t f[6] = {GIMBAL_FRAME_HEAD, id, GIMBAL_CMD_QUERY, 0x01, 0, GIMBAL_FRAME_TAIL};
    f[4] = calc_bcc(f, 4);
    motor_send(f, 6);
}

/* ========== 解析电机反馈 ========== */
static void parse_motor_feedback(void)
{
    if (!motor_rx_ready) return;
    motor_rx_ready = 0;

    uint8_t start = 0;
    for (uint8_t i = 0; i < motor_rx_idx; i++) {
        if (motor_rx_buf[i] == GIMBAL_FRAME_HEAD) { start = i; break; }
    }

    if (motor_rx_idx - start < 9) return;
    if (motor_rx_buf[start + 8] != GIMBAL_FRAME_TAIL) return;

    uint8_t bcc = 0;
    for (uint8_t i = start; i < start + 7; i++) bcc ^= motor_rx_buf[i];
    if (bcc != motor_rx_buf[start + 7]) return;

    uint8_t id = motor_rx_buf[start + 1];
    int32_t data = ((int32_t)motor_rx_buf[start + 3] << 24) |
                   ((int32_t)motor_rx_buf[start + 4] << 16) |
                   ((int32_t)motor_rx_buf[start + 5] << 8)  |
                   ((int32_t)motor_rx_buf[start + 6]);

    if (id == 0x01) {
        g_status.actual[GIMBAL_AXIS_PITCH] = data;
        g_status.actual_deg[GIMBAL_AXIS_PITCH] = (float)data * GIMBAL_UNIT_TO_DEG;
    } else if (id == 0x02) {
        g_status.actual[GIMBAL_AXIS_YAW] = data;
        g_status.actual_deg[GIMBAL_AXIS_YAW] = (float)data * GIMBAL_UNIT_TO_DEG;
    }

    motor_rx_idx = 0;
}

/* ========================================================
 *  视觉通信部分（UART0 ← 视觉模块）
 * ======================================================== */

/* 视觉接收缓冲 */
static volatile uint8_t  vis_rx_buf[VISION_RX_BUF_SIZE];
static volatile uint8_t  vis_rx_idx = 0;
static volatile uint8_t  vis_rx_ready = 0;

/* 视觉数据 */
static volatile float    vis_dx = 0.0f;    /* 最新水平偏差 (mm) */
static volatile float    vis_dy = 0.0f;    /* 最新垂直偏差 (mm) */
static volatile uint8_t  vis_new_data = 0; /* 有新数据标志 */
static volatile uint32_t vis_last_tick = 0; /* 最后收到数据的时间 */

/* 调试计数器 */
static volatile uint32_t vis_irq_count = 0;   /* 中断触发次数 */
static volatile uint32_t vis_parse_count = 0;  /* 成功解析次数 */
static volatile uint32_t vis_parse_fail = 0;   /* 解析失败次数 */
static volatile uint32_t vis_irq_cnt = 0;  /* 中断触发计数（调试用） */
static volatile uint32_t vis_parse_cnt = 0; /* 解析成功计数（调试用） */

/* 滤波后的偏差 */
static float vis_dx_filtered = 0.0f;
static float vis_dy_filtered = 0.0f;
static uint8_t vis_first_run = 1;

/* ========== 手动解析浮点数 ========== */
static float my_atof(const uint8_t *buf, uint8_t len)
{
    float result = 0.0f;
    float sign = 1.0f;
    uint8_t i = 0;
    uint8_t frac_div = 1;

    /* 符号 */
    if (i < len && buf[i] == '-') { sign = -1.0f; i++; }
    else if (i < len && buf[i] == '+') { i++; }

    /* 整数部分 */
    while (i < len && buf[i] >= '0' && buf[i] <= '9') {
        result = result * 10.0f + (float)(buf[i] - '0');
        i++;
    }

    /* 小数部分 */
    if (i < len && buf[i] == '.') {
        i++;
        while (i < len && buf[i] >= '0' && buf[i] <= '9') {
            result = result * 10.0f + (float)(buf[i] - '0');
            frac_div *= 10;
            i++;
        }
        result /= (float)frac_div;
    }

    return result * sign;
}

/* ========== 解析视觉数据 "$DX,DY" ========== */
static uint8_t parse_vision_frame(void)
{
    uint8_t len = vis_rx_idx;

    /* 找帧头 '$' */
    uint8_t start = 0xFF;
    for (uint8_t i = 0; i < len; i++) {
        if (vis_rx_buf[i] == '$') { start = i; break; }
    }
    if (start == 0xFF) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 找逗号 */
    uint8_t comma = 0xFF;
    for (uint8_t i = start + 1; i < len; i++) {
        if (vis_rx_buf[i] == ',') { comma = i; break; }
    }
    if (comma == 0xFF) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 解析 DX */
    uint8_t dx_len = comma - start - 1;
    if (dx_len == 0 || dx_len > 10) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    /* 解析 DY */
    uint8_t dy_len = len - comma - 1;
    if (dy_len == 0 || dy_len > 10) { vis_rx_idx = 0; vis_parse_fail++; return 0; }

    vis_dx = my_atof(&vis_rx_buf[start + 1], dx_len);
    vis_dy = my_atof(&vis_rx_buf[comma + 1], dy_len);
    vis_new_data = 1;
    vis_parse_cnt++;

    vis_rx_idx = 0;
    return 1;
}

/* ========== 限幅 ========== */
static float clamp_f(float val, float min, float max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

/* ========================================================
 *  公共接口 - 电机控制
 * ======================================================== */

void Gimbal_Init(void)
{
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
    motor_rx_idx = 0;
    motor_rx_ready = 0;
    vis_rx_idx = 0;
    vis_rx_ready = 0;
    vis_dx = 0;
    vis_dy = 0;
    vis_new_data = 0;
    vis_first_run = 1;

    delay_cycles((CPUCLK_FREQ / 1000) * 1500);

    motor_enable(0x01);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_enable(0x02);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_mode(0x01, GIMBAL_MODE_POS);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_mode(0x02, GIMBAL_MODE_POS);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_speed(0x01, g_config.speed);  delay_cycles((CPUCLK_FREQ / 1000) * 10);
    motor_set_speed(0x02, g_config.speed);  delay_cycles((CPUCLK_FREQ / 1000) * 10);

    g_status.enabled = 1;
    g_status.ready = 1;
}

void Gimbal_Update(void)
{
    /* 先下发目标位置 */
    motor_set_pos(0x01, g_status.target[GIMBAL_AXIS_PITCH]);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);
    motor_set_pos(0x02, g_status.target[GIMBAL_AXIS_YAW]);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);

    /* 再查询实际位置 */
    motor_query_pos(0x01);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);
    motor_query_pos(0x02);
    delay_cycles((CPUCLK_FREQ / 1000) * 5);

    parse_motor_feedback();
}

void Gimbal_SetAngle(uint8_t axis, float deg)
{
    if (axis >= GIMBAL_AXIS_NUM) return;

    float min_deg = (axis == GIMBAL_AXIS_YAW) ? g_config.yaw_min : g_config.pitch_min;
    float max_deg = (axis == GIMBAL_AXIS_YAW) ? g_config.yaw_max : g_config.pitch_max;
    deg = clamp_f(deg, min_deg, max_deg);

    g_status.target[axis] = (int32_t)(deg * GIMBAL_DEG_TO_UNIT);
}

void Gimbal_AdjustYaw(float delta_deg)
{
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
    motor_set_pos(0x01, g_status.actual[GIMBAL_AXIS_PITCH]);
    motor_set_pos(0x02, g_status.actual[GIMBAL_AXIS_YAW]);
    g_status.target[GIMBAL_AXIS_PITCH] = g_status.actual[GIMBAL_AXIS_PITCH];
    g_status.target[GIMBAL_AXIS_YAW]   = g_status.actual[GIMBAL_AXIS_YAW];
}

/* ========================================================
 *  公共接口 - 视觉处理
 * ======================================================== */

uint8_t Gimbal_VisionProcess(void)
{
    /* 解析视觉帧 */
    if (!vis_new_data) return 0;
    vis_new_data = 0;

    float dx = vis_dx;  /* mm */
    float dy = vis_dy;  /* mm */

    /* 死区过滤（单位：mm） */
    if (dx > -VISION_DEADZONE_MM && dx < VISION_DEADZONE_MM) dx = 0.0f;
    if (dy > -VISION_DEADZONE_MM && dy < VISION_DEADZONE_MM) dy = 0.0f;

    /* 低通滤波（EMA）— 视觉侧已做平滑，这里轻滤波即可 */
    if (vis_first_run) {
        vis_dx_filtered = dx;
        vis_dy_filtered = dy;
        vis_first_run = 0;
    } else {
        vis_dx_filtered = VISION_ALPHA * dx + (1.0f - VISION_ALPHA) * vis_dx_filtered;
        vis_dy_filtered = VISION_ALPHA * dy + (1.0f - VISION_ALPHA) * vis_dy_filtered;
    }

    /* 比例控制：mm → 角度增量 (°) */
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

uint32_t Gimbal_VisionGetIRQCount(void)
{
    return vis_irq_cnt;
}

uint32_t Gimbal_VisionGetParseCount(void)
{
    return vis_parse_cnt;
}

uint32_t Gimbal_VisionGetParseFail(void)
{
    return vis_parse_fail;
}

/* ========================================================
 *  中断处理
 * ======================================================== */

void Gimbal_MotorIRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(MOTOR_INST))
    {
    case DL_UART_IIDX_RX:
        if (motor_rx_idx < GIMBAL_RX_BUF_SIZE)
            motor_rx_buf[motor_rx_idx++] = (uint8_t)DL_UART_receiveData(MOTOR_INST);
        if (motor_rx_idx >= 9) motor_rx_ready = 1;
        break;
    default:
        break;
    }
}

void Gimbal_VisionIRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(VISION_INST))
    {
    case DL_UART_IIDX_RX:
    {
        uint8_t ch = (uint8_t)DL_UART_receiveData(VISION_INST);
        vis_irq_cnt++;

        /* 收到换行(\r 或 \n) → 一帧结束 */
        if (ch == 0x0A || ch == 0x0D) {
            if (vis_rx_idx > 0) {
                vis_rx_ready = 1;
                parse_vision_frame();
                vis_last_tick++;
            }
            vis_rx_idx = 0;
        }
        /* 收到字面 \n (反斜杠+n) → 也当帧尾 */
        else if (ch == 'n' && vis_rx_idx > 0 &&
                 vis_rx_buf[vis_rx_idx - 1] == '\\') {
            vis_rx_idx--;
            vis_rx_ready = 1;
            parse_vision_frame();
            vis_last_tick++;
            vis_rx_idx = 0;
        }
        else {
            if (vis_rx_idx < VISION_RX_BUF_SIZE - 1)
                vis_rx_buf[vis_rx_idx++] = ch;
            else
                vis_rx_idx = 0; /* 溢出重置 */
        }
        break;
    }
    default:
        break;
    }
}
