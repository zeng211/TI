/**
 * tracking.c
 * ----------------------------------------------------------------------
 * 作用: 实现红外循迹 + 位置式 PID + 启停线检测。
 *
 * 传感器排布约定(从车头看,从左到右编号 0 ~ IR_SENSOR_NUM-1):
 *
 *      车头方向
 *   ─────────────────
 *   ↑  0  1  2  3  4  5  6
 *   ─────────────────
 *   左侧            右侧
 *
 * 引脚命名(在 SysConfig 中把对应 GPIO 输入命名为 IR0~IR7):
 *   IR0_PORT/IR0_PIN, IR1_PORT/IR1_PIN, ... 依此类推
 *
 * TCRT5000 输出特性: 检测到黑线 -> 输出低电平(读到的引脚值为 0)
 *                    检测到白底 -> 输出高电平(读到的引脚值为 1)
 * ----------------------------------------------------------------------
 */
#include "tracking.h"

/* 引脚表: 把分散的 SysConfig 宏集中成一个数组,方便循环访问。
   注意: 数组长度必须 >= IR_SENSOR_NUM，多出的不会被使用。 */
typedef struct {
    GPIO_Regs *port;   /* GPIO 端口基地址 */
    uint32_t   mask;   /* 引脚掩码 */
} IR_Pin_t;

static const IR_Pin_t g_ir_pins[] = {
    { IR0_PORT, IR0_PIN },
    { IR1_PORT, IR1_PIN },
    { IR2_PORT, IR2_PIN },
    { IR3_PORT, IR3_PIN },
    { IR4_PORT, IR4_PIN },
    { IR5_PORT, IR5_PIN },
    { IR6_PORT, IR6_PIN },
#if IR_SENSOR_NUM >= 8
    { IR7_PORT, IR7_PIN },
#endif
};

/* PID 内部变量 */
static float g_pid_integral = 0.0f;   /* 误差积分项 */
static float g_pid_last_err = 0.0f;   /* 上一次误差,用于微分 */

void Tracking_Init(void)
{
    g_pid_integral = 0.0f;
    g_pid_last_err = 0.0f;
}

int Tracking_ReadSensors(uint8_t state[IR_SENSOR_NUM])
{
    int black_count = 0;
    int i;

    for (i = 0; i < IR_SENSOR_NUM; i++) {
        /* DL_GPIO_readPins 返回的是引脚电平(掩码形式),
           非 0 表示高电平(白底),0 表示低电平(黑线) */
        uint32_t val = DL_GPIO_readPins(g_ir_pins[i].port, g_ir_pins[i].mask);
        state[i] = (val != 0) ? 1 : 0;   /* 1=白底, 0=黑线 */
        if (state[i] == 0) {
            black_count++;
        }
    }
    return black_count;
}

float Tracking_GetOffset(void)
{
    uint8_t state[IR_SENSOR_NUM];
    int black = Tracking_ReadSensors(state);
    int i;

    /* 全黑(启停线)或全白(丢线): 偏移量返回 0,交给上层状态机处理 */
    if (black == 0 || black == IR_SENSOR_NUM) {
        return 0.0f;
    }

    /* 加权平均法: 用所有黑线传感器的位置索引取平均,
       再归一化到 -1.0~+1.0。
       center = (N-1)/2 是中心位置索引,
       偏移 = (平均位置 - center) / center */
    float center = (IR_SENSOR_NUM - 1) / 2.0f;
    float sum_index = 0.0f;
    float sum_weight = 0.0f;

    for (i = 0; i < IR_SENSOR_NUM; i++) {
        if (state[i] == 0) {       /* 该传感器在黑线上 */
            sum_index  += (float)i;
            sum_weight += 1.0f;
        }
    }
    if (sum_weight == 0.0f) {
        return 0.0f;
    }

    float avg = sum_index / sum_weight;          /* 黑线平均位置 */
    float offset = (avg - center) / center;      /* 归一化: -1.0~+1.0 */
    return offset;
}

int Tracking_PIDCalc(float offset)
{
    float err   = offset;                 /* 误差 = 偏移量 */
    float deriv = err - g_pid_last_err;   /* 误差变化率(微分) */
    float out;

    /* 积分累加 */
    g_pid_integral += err;

    /* 积分限幅: 防止积分饱和导致超调过大。
       限制 |Ki * integral| <= PID_OUT_LIMIT */
    float int_limit = PID_OUT_LIMIT / (PID_KI + 1e-6f);
    if (g_pid_integral >  int_limit) g_pid_integral =  int_limit;
    if (g_pid_integral < -int_limit) g_pid_integral = -int_limit;

    /* 位置式 PID 公式:
       u(k) = Kp*e(k) + Ki*Σe(i) + Kd*(e(k)-e(k-1)) */
    out = PID_KP * err + PID_KI * g_pid_integral + PID_KD * deriv;

    g_pid_last_err = err;

    /* 输出限幅 */
    if (out >  PID_OUT_LIMIT) out =  PID_OUT_LIMIT;
    if (out < -PID_OUT_LIMIT) out = -PID_OUT_LIMIT;

    return (int)out;
}

int Tracking_CheckStartStop(void)
{
    uint8_t state[IR_SENSOR_NUM];
    int black = Tracking_ReadSensors(state);
    /* 大部分传感器同时为黑 -> 判定为启停线 */
    return (black >= START_STOP_THRESHOLD) ? 1 : 0;
}
