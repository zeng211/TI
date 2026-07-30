/**
 * tracking.c - 5路红外循迹实现
 *
 * 依赖说明（需要你已有的 motor.h 提供以下函数）：
 *   void Motor_Init(void);
 *   void Motor_SetPWM(int16_t leftPWM, int16_t rightPWM);  // -1000~+1000, 正=前进
 *   void Motor_Stop(void);
 * 若你的 motor.h 函数名不同，请把本文件里的 Motor_SetPWM / Motor_Stop 改成你的函数名。
 */
#include "tracking.h"
#include "motor.h"          // <-- 你已有的电机驱动头文件

/* 传感器端口/引脚表，方便用循环读取 */
static GPIO_Regs * const s_port[TRACK_SENSOR_NUM] = {
    SENS0_PORT, SENS1_PORT, SENS2_PORT, SENS3_PORT, SENS4_PORT
};
static const uint32_t s_pin[TRACK_SENSOR_NUM] = {
    SENS0_PIN, SENS1_PIN, SENS2_PIN, SENS3_PIN, SENS4_PIN
};

/* PID 内部状态（static 只在本文件可见） */
static float s_integral   = 0.0f;
static float s_lastError  = 0.0f;

/* 脱线时沿用上一次偏移，避免突变 */
static float s_lastOffset = 0.0f;

/* 启停线检测防抖计数 */
static uint8_t s_startLineCount = 0;

/* 最近一次读到的黑线传感器数（供调试/OLED显示） */
static uint8_t s_sensorCount = 0;

/* -----------------------------------------------------------------------
 * 初始化
 * --------------------------------------------------------------------- */
void Tracking_Init(void)
{
    s_integral = 0.0f;
    s_lastError = 0.0f;
    s_lastOffset = 0.0f;
    s_startLineCount = 0;
    s_sensorCount = 0;
}

/* -----------------------------------------------------------------------
 * 读取5路传感器状态
 *   state[i] = 0 表示第i路检测到黑线
 *   state[i] = 1 表示第i路检测到白底
 * --------------------------------------------------------------------- */
void Tracking_ReadSensors(uint8_t state[TRACK_SENSOR_NUM])
{
    uint8_t i;
    for (i = 0; i < TRACK_SENSOR_NUM; i++) {
        /* DL_GPIO_readPins 返回该引脚的电平位，非0=高电平 */
        uint8_t bit = (DL_GPIO_readPins(s_port[i], s_pin[i]) != 0) ? 1 : 0;
#if (TRACK_SENSOR_INVERT == 0)
        bit ^= 1;       // 极性相反时取反
#endif
        state[i] = bit; // 0=黑线, 1=白底
    }
}

/* -----------------------------------------------------------------------
 * 计算归一化偏移量
 *   传感器位置权重（左->右）：-2, -1, 0, +1, +2
 *   offset = Σ(位置*黑线标志) / Σ(黑线标志)，再除以2归一化到 -1~+1
 *   全部脱线时沿用上次偏移
 * --------------------------------------------------------------------- */
float Tracking_GetOffset(void)
{
    /* 传感器位置：左两路负，中间0，右两路正 */
    static const float pos[TRACK_SENSOR_NUM] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };
    uint8_t state[TRACK_SENSOR_NUM];
    uint8_t i;
    float sumWeighted = 0.0f;
    float sumCount    = 0.0f;

    Tracking_ReadSensors(state);

    /* 统计黑线数并加权 */
    s_sensorCount = 0;
    for (i = 0; i < TRACK_SENSOR_NUM; i++) {
        if (state[i] == 0) {            // 0 = 黑线
            sumWeighted += pos[i];
            sumCount    += 1.0f;
            s_sensorCount++;
        }
    }

    if (sumCount == 0.0f) {
        /* 没有传感器看到黑线（脱线），沿用上次偏移 */
        return s_lastOffset;
    }

    float offset = sumWeighted / sumCount;   // 范围 -2 ~ +2
    offset = offset / 2.0f;                   // 归一化到 -1 ~ +1

    s_lastOffset = offset;
    return offset;
}

/* -----------------------------------------------------------------------
 * 位置式 PID 计算
 *   输入：offset（目标偏移为0）
 *   输出：差速 turn（加到左轮，减到右轮）
 *   注意：若发现车往反方向纠，把 turn 的符号反过来，或调换电机接线
 * --------------------------------------------------------------------- */
int16_t Tracking_PIDCalc(float offset)
{
    float error = offset;            // 目标偏移=0
    float derivative;

    s_integral += error;
    /* 积分限幅 */
    if (s_integral >  TRACK_INT_MAX) s_integral =  TRACK_INT_MAX;
    if (s_integral < -TRACK_INT_MAX) s_integral = -TRACK_INT_MAX;

    derivative = error - s_lastError;
    s_lastError = error;

    float out = TRACK_KP * error + TRACK_KI * s_integral + TRACK_KD * derivative;
    return (int16_t)out;
}

/* 复位 PID 内部状态（每次发车前调用） */
void Tracking_ResetPID(void)
{
    s_integral  = 0.0f;
    s_lastError = 0.0f;
    s_lastOffset = 0.0f;
}

/* -----------------------------------------------------------------------
 * 启停线检测
 *   当同时检测到黑线的传感器数 >= STARTLINE_THRESHOLD，且连续
 *   STARTLINE_DEBOUNCE 次都满足，才判定为启停线（防抖）
 * --------------------------------------------------------------------- */
bool Tracking_CheckStartLine(void)
{
    uint8_t state[TRACK_SENSOR_NUM];
    uint8_t i;
    uint8_t cnt = 0;

    Tracking_ReadSensors(state);
    for (i = 0; i < TRACK_SENSOR_NUM; i++) {
        if (state[i] == 0) cnt++;
    }

    if (cnt >= STARTLINE_THRESHOLD) {
        if (s_startLineCount < 255) s_startLineCount++;
        if (s_startLineCount >= STARTLINE_DEBOUNCE) {
            return true;
        }
    } else {
        s_startLineCount = 0;   // 不满足则清零
    }
    return false;
}

/* 返回最近一次读到的黑线传感器数（供调试显示） */
uint8_t Tracking_GetSensorCount(void)
{
    return s_sensorCount;
}

/* -----------------------------------------------------------------------
 * 综合更新：读偏移 -> PID -> 差速驱动电机
 *   在循迹状态下由主循环反复调用
 * --------------------------------------------------------------------- */
void Tracking_Update(void)
{
    float offset = Tracking_GetOffset();
    int16_t turn = Tracking_PIDCalc(offset);

    int16_t left  = BASE_SPEED + turn;   // 左轮
    int16_t right = BASE_SPEED - turn;   // 右轮

    /* PWM 限幅 */
    if (left  >  PWM_MAX) left  =  PWM_MAX;
    if (left  <  PWM_MIN) left  =  PWM_MIN;
    if (right >  PWM_MAX) right =  PWM_MAX;
    if (right <  PWM_MIN) right =  PWM_MIN;

    Motor_SetPWM(left, right);
}
