/**
 * @file    motor.c
 * @brief   TB6612电机驱动模块实现
 * @note    使用MSPM0G3507的TimerA0产生双路PWM，GPIO控制方向
 *
 * 硬件连接:
 *   TB6612 PWMA -> PA0 (TimerA0_CCP0)
 *   TB6612 AIN1 -> PA1
 *   TB6612 AIN2 -> PA2
 *   TB6612 PWMB -> PA3 (TimerA0_CCP1)
 *   TB6612 BIN1 -> PA4
 *   TB6612 BIN2 -> PA5
 *   TB6612 STBY -> PA6 (接高电平使能)
 */

#include "motor.h"
#include "ti_msp_dl_config.h"

/* ============================================================
 * 内部变量 - 保存电机当前状态
 * ============================================================ */
static MotorState_t left_motor_state = {0};
static MotorState_t right_motor_state = {0};

/* ============================================================
 * MOTOR_Init
 * @brief  初始化电机驱动
 *         1. 配置PWM定时器 (SysConfig已初始化，此处仅启动)
 *         2. 配置方向GPIO为输出
 *         3. 使能TB6612 (STBY接高)
 *         4. 初始状态停止
 * ============================================================ */
void MOTOR_Init(void)
{
    /* 1. 方向引脚设为输出 */
    DL_GPIO_initDigitalOutput(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
    DL_GPIO_initDigitalOutput(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
    DL_GPIO_initDigitalOutput(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
    DL_GPIO_initDigitalOutput(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);

    /* 2. STBY使能引脚设为输出，初始高电平(使能TB6612) */
    DL_GPIO_initDigitalOutput(MOTOR_STBY_PORT, MOTOR_STBY_PIN);
    DL_GPIO_setPins(MOTOR_STBY_PORT, MOTOR_STBY_PIN);

    /* 3. 启动TimerA0的PWM计数器 (SysConfig已配置好PWM) */
    DL_TimerA_startCounter(TIMERA0_GPT0_INST);

    /* 4. 初始化为停止状态 */
    MOTOR_StopAll();
}

/* ============================================================
 * MOTOR_SetLeftSpeed
 * @brief  设置左电机速度（带方向）
 * @param  speed: 正负值表示方向，绝对值为PWM值
 *
 * 工作流程:
 *   speed > 0: 正转, IN1=1, IN2=0, PWM=speed
 *   speed < 0: 反转, IN1=0, IN2=1, PWM=|speed|
 *   speed = 0: 停止, IN1=0, IN2=0, PWM=0
 * ============================================================ */
void MOTOR_SetLeftSpeed(int32_t speed)
{
    /* 限幅: PWM值不能超过周期 */
    speed = constrain(speed, -(int32_t)MOTOR_PWM_PERIOD_TICKS, (int32_t)MOTOR_PWM_PERIOD_TICKS);

    if (speed > 0) {
        /* 正转 */
        DL_GPIO_setPins(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);   /* IN1 = 1 */
        DL_GPIO_clearPins(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN); /* IN2 = 0 */
        left_motor_state.dir = MOTOR_FORWARD;
    } else if (speed < 0) {
        /* 反转 */
        DL_GPIO_clearPins(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN); /* IN1 = 0 */
        DL_GPIO_setPins(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);   /* IN2 = 1 */
        left_motor_state.dir = MOTOR_BACKWARD;
        speed = -speed;  /* 取绝对值作为PWM */
    } else {
        /* 停止 */
        DL_GPIO_clearPins(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
        DL_GPIO_clearPins(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
        left_motor_state.dir = MOTOR_STOP;
    }

    /* 设置PWM占空比 */
    MOTOR_SetLeftPWM((uint32_t)speed);
    left_motor_state.pwm = (uint32_t)speed;
}

/* ============================================================
 * MOTOR_SetRightSpeed
 * @brief  设置右电机速度（带方向）
 * @param  speed: 正负值表示方向，绝对值为PWM值
 * ============================================================ */
void MOTOR_SetRightSpeed(int32_t speed)
{
    /* 限幅 */
    speed = constrain(speed, -(int32_t)MOTOR_PWM_PERIOD_TICKS, (int32_t)MOTOR_PWM_PERIOD_TICKS);

    if (speed > 0) {
        /* 正转 */
        DL_GPIO_setPins(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
        DL_GPIO_clearPins(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        right_motor_state.dir = MOTOR_FORWARD;
    } else if (speed < 0) {
        /* 反转 */
        DL_GPIO_clearPins(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
        DL_GPIO_setPins(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        right_motor_state.dir = MOTOR_BACKWARD;
        speed = -speed;
    } else {
        /* 停止 */
        DL_GPIO_clearPins(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
        DL_GPIO_clearPins(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);
        right_motor_state.dir = MOTOR_STOP;
    }

    MOTOR_SetRightPWM((uint32_t)speed);
    right_motor_state.pwm = (uint32_t)speed;
}

/* ============================================================
 * MOTOR_SetSpeed
 * @brief  同时设置左右电机
 * @param  left_speed:  左电机PWM
 * @param  right_speed: 右电机PWM
 * ============================================================ */
void MOTOR_SetSpeed(int32_t left_speed, int32_t right_speed)
{
    MOTOR_SetLeftSpeed(left_speed);
    MOTOR_SetRightSpeed(right_speed);
}

/* ============================================================
 * MOTOR_StopAll
 * @brief  停止所有电机
 *         刹车方式: IN1=0, IN2=0, PWM=0
 * ============================================================ */
void MOTOR_StopAll(void)
{
    /* 所有方向引脚拉低 */
    DL_GPIO_clearPins(MOTOR_LEFT_DIR1_PORT, MOTOR_LEFT_DIR1_PIN);
    DL_GPIO_clearPins(MOTOR_LEFT_DIR2_PORT, MOTOR_LEFT_DIR2_PIN);
    DL_GPIO_clearPins(MOTOR_RIGHT_DIR1_PORT, MOTOR_RIGHT_DIR1_PIN);
    DL_GPIO_clearPins(MOTOR_RIGHT_DIR2_PORT, MOTOR_RIGHT_DIR2_PIN);

    /* PWM清零 */
    MOTOR_SetLeftPWM(0);
    MOTOR_SetRightPWM(0);

    left_motor_state.dir = MOTOR_STOP;
    left_motor_state.pwm = 0;
    right_motor_state.dir = MOTOR_STOP;
    right_motor_state.pwm = 0;
}

/* ============================================================
 * MOTOR_SetLeftPWM
 * @brief  直接设置左电机PWM计数值
 * @param  pwm: PWM计数值 (0 ~ MOTOR_PWM_PERIOD_TICKS)
 * ============================================================ */
void MOTOR_SetLeftPWM(uint32_t pwm)
{
    /* 限幅 */
    if (pwm > MOTOR_PWM_PERIOD_TICKS) {
        pwm = MOTOR_PWM_PERIOD_TICKS;
    }
    /* 设置CCR寄存器改变占空比 */
    DL_TimerA_setCaptureCompareValue(TIMERA0_GPT0_INST, DL_TIMERA_CC0_INDEX, pwm);
}

/* ============================================================
 * MOTOR_SetRightPWM
 * @brief  直接设置右电机PWM计数值
 * @param  pwm: PWM计数值 (0 ~ MOTOR_PWM_PERIOD_TICKS)
 * ============================================================ */
void MOTOR_SetRightPWM(uint32_t pwm)
{
    /* 限幅 */
    if (pwm > MOTOR_PWM_PERIOD_TICKS) {
        pwm = MOTOR_PWM_PERIOD_TICKS;
    }
    /* CCP1 对应右电机PWM */
    DL_TimerA_setCaptureCompareValue(TIMERA0_GPT0_INST, DL_TIMERA_CC1_INDEX, pwm);
}
