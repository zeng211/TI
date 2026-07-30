/**
 * @file    motor.h
 * @brief   TB6612电机驱动模块头文件
 * @note    基于MSPM0G3507的TimerA PWM输出和GPIO方向控制
 */

#ifndef MOTOR_H_
#define MOTOR_H_

#include "car_config.h"

/* ============================================================
 * 电机方向枚举
 * TB6612真值表:
 *   IN1=1, IN2=0 -> 正转 (CW)
 *   IN1=0, IN2=1 -> 反转 (CCW)
 *   IN1=0, IN2=0 -> 刹车/停止
 *   IN1=1, IN2=1 -> 滑行停止
 * ============================================================ */
typedef enum {
    MOTOR_STOP = 0,     /* 停止/刹车 */
    MOTOR_FORWARD,      /* 正转 */
    MOTOR_BACKWARD      /* 反转 */
} MotorDir_t;

/* ============================================================
 * 电机数据结构
 * ============================================================ */
typedef struct {
    uint32_t pwm;       /* 当前PWM值 (0 ~ MOTOR_PWM_PERIOD_TICKS) */
    MotorDir_t dir;     /* 当前方向 */
} MotorState_t;

/* ============================================================
 * 函数声明
 * ============================================================ */

/**
 * @brief  电机初始化
 * @note   配置PWM定时器和方向GPIO，使能TB6612
 */
void MOTOR_Init(void);

/**
 * @brief  设置左电机速度
 * @param  speed: PWM值 (负值反向，0停止)
 */
void MOTOR_SetLeftSpeed(int32_t speed);

/**
 * @brief  设置右电机速度
 * @param  speed: PWM值 (负值反向，0停止)
 */
void MOTOR_SetRightSpeed(int32_t speed);

/**
 * @brief  同时设置左右电机速度（差速控制）
 * @param  left_speed:  左电机PWM值
 * @param  right_speed: 右电机PWM值
 */
void MOTOR_SetSpeed(int32_t left_speed, int32_t right_speed);

/**
 * @brief  停止所有电机
 */
void MOTOR_StopAll(void);

/**
 * @brief  设置左电机PWM占空比 (直接设置，带限幅)
 * @param  pwm: PWM计数值
 */
void MOTOR_SetLeftPWM(uint32_t pwm);

/**
 * @brief  设置右电机PWM占空比 (直接设置，带限幅)
 * @param  pwm: PWM计数值
 */
void MOTOR_SetRightPWM(uint32_t pwm);

#endif /* MOTOR_H_ */
