/**
 * motor.h
 * ----------------------------------------------------------------------
 * 作用: TB6612 双直流电机驱动接口。
 *       每个电机用 1 路 PWM(控制速度) + 2 个方向引脚(控制正反转)。
 * ----------------------------------------------------------------------
 */
#ifndef MOTOR_H
#define MOTOR_H

#include "config.h"

/* 初始化电机(启动 PWM 计数) */
void Motor_Init(void);

/**
 * 设置左轮速度
 * speed: -MOTOR_PWM_MAX ~ +MOTOR_PWM_MAX
 *        正值 = 前进, 负值 = 后退, 0 = 停止
 */
void Motor_SetLeft(int speed);

/**
 * 设置右轮速度
 * speed: 同上
 */
void Motor_SetRight(int speed);

/* 同时设置左右轮速度 */
void Motor_SetSpeed(int left, int right);

/* 两轮立即停止(滑行) */
void Motor_Stop(void);

#endif /* MOTOR_H */
