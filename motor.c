/**
 * motor.c
 * ----------------------------------------------------------------------
 * 作用: 实现 TB6612 双电机驱动。
 *
 * 硬件接线约定(需在 SysConfig 中按下表命名):
 *   ┌──────────────┬─────────────────────────────────────────┐
 *   │   SysConfig  │   说明                                  │
 *   │   命名       │                                         │
 *   ├──────────────┼─────────────────────────────────────────┤
 *   │ MOTOR_PWM_INST        │ PWM 定时器实例(例如 TIMG1)       │
 *   │ MOTOR_LEFT_CC_IDX     │ 左轮 PWM 通道索引                 │
 *   │ MOTOR_RIGHT_CC_IDX    │ 右轮 PWM 通道索引                 │
 *   │ MOTOR_LEFT_PORT       │ 左轮方向引脚所在 GPIO 端口         │
 *   │ MOTOR_LEFT_IN1_PIN    │ 左轮 IN1 引脚掩码                 │
 *   │ MOTOR_LEFT_IN2_PIN    │ 左轮 IN2 引脚掩码                 │
 *   │ MOTOR_RIGHT_PORT      │ 右轮方向引脚所在 GPIO 端口         │
 *   │ MOTOR_RIGHT_IN1_PIN   │ 右轮 IN1 引脚掩码                 │
 *   │ MOTOR_RIGHT_IN2_PIN   │ 右轮 IN2 引脚掩码                 │
 *   └──────────────┴─────────────────────────────────────────┘
 *
 * 控制逻辑(TB6612 真值表):
 *   IN1=1, IN2=0, PWM=占空比 -> 正转
 *   IN1=0, IN2=1, PWM=占空比 -> 反转
 *   IN1=0, IN2=0             -> 滑行(自由停止)
 *   IN1=1, IN2=1             -> 短刹车(电机短路制动，停车时更稳)
 *
 * PWM 频率在 SysConfig 中配置为 10kHz，本文件不做频率计算。
 * ----------------------------------------------------------------------
 */
#include "motor.h"

/* 设置某一路 PWM 占空比
 * cc_idx: 通道索引(MOTOR_LEFT_CC_IDX / MOTOR_RIGHT_CC_IDX)
 * value : 0 ~ MOTOR_PWM_MAX
 */
static void Motor_SetPWM(uint32_t cc_idx, int value)
{
    if (value < 0) value = 0;
    if (value > MOTOR_PWM_MAX) value = MOTOR_PWM_MAX;
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, cc_idx, (uint32_t)value);
}

void Motor_Init(void)
{
    /* 引脚与 PWM 外设的初始化由 SysConfig 生成的 SYSCFG_DL_init() 完成，
       这里只需启动 PWM 定时器计数即可。 */
    DL_Timer_startCounter(MOTOR_PWM_INST);

    /* 上电默认两轮停止 */
    Motor_Stop();
}

void Motor_SetLeft(int speed)
{
    if (speed >= 0) {
        /* 正转: IN1=1, IN2=0 */
        DL_GPIO_setPins  (MOTOR_LEFT_PORT, MOTOR_LEFT_IN1_PIN);
        DL_GPIO_clearPins(MOTOR_LEFT_PORT, MOTOR_LEFT_IN2_PIN);
        Motor_SetPWM(MOTOR_LEFT_CC_IDX, speed);
    } else {
        /* 反转: IN1=0, IN2=1 */
        DL_GPIO_clearPins(MOTOR_LEFT_PORT, MOTOR_LEFT_IN1_PIN);
        DL_GPIO_setPins  (MOTOR_LEFT_PORT, MOTOR_LEFT_IN2_PIN);
        Motor_SetPWM(MOTOR_LEFT_CC_IDX, -speed);
    }
}

void Motor_SetRight(int speed)
{
    if (speed >= 0) {
        DL_GPIO_setPins  (MOTOR_RIGHT_PORT, MOTOR_RIGHT_IN1_PIN);
        DL_GPIO_clearPins(MOTOR_RIGHT_PORT, MOTOR_RIGHT_IN2_PIN);
        Motor_SetPWM(MOTOR_RIGHT_CC_IDX, speed);
    } else {
        DL_GPIO_clearPins(MOTOR_RIGHT_PORT, MOTOR_RIGHT_IN1_PIN);
        DL_GPIO_setPins  (MOTOR_RIGHT_PORT, MOTOR_RIGHT_IN2_PIN);
        Motor_SetPWM(MOTOR_RIGHT_CC_IDX, -speed);
    }
}

void Motor_SetSpeed(int left, int right)
{
    Motor_SetLeft(left);
    Motor_SetRight(right);
}

void Motor_Stop(void)
{
    /* 占空比清零 + 方向引脚拉低(滑行)。
       若希望停车更"硬"，可把 IN1/IN2 都置 1 实现短刹车。 */
    Motor_SetPWM(MOTOR_LEFT_CC_IDX,  0);
    Motor_SetPWM(MOTOR_RIGHT_CC_IDX, 0);
    DL_GPIO_clearPins(MOTOR_LEFT_PORT,
                      MOTOR_LEFT_IN1_PIN | MOTOR_LEFT_IN2_PIN);
    DL_GPIO_clearPins(MOTOR_RIGHT_PORT,
                      MOTOR_RIGHT_IN1_PIN | MOTOR_RIGHT_IN2_PIN);
}
