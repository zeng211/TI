#ifndef HARDWARE_H
#define HARDWARE_H

/*
 * ============================================================
 *  硬件引脚定义 - 方便集中管理，修改引脚只需改这里
 * ============================================================
 */

/* 五路红外传感器引脚 (从左到右: S1~S5) */
#define SENSOR_S1_PIN   GPIO_PIN_0
#define SENSOR_S1_PORT  GPIOA
#define SENSOR_S2_PIN   GPIO_PIN_1
#define SENSOR_S2_PORT  GPIOA
#define SENSOR_S3_PIN   GPIO_PIN_2
#define SENSOR_S3_PORT  GPIOA
#define SENSOR_S4_PIN   GPIO_PIN_3
#define SENSOR_S4_PORT  GPIOA
#define SENSOR_S5_PIN   GPIO_PIN_4
#define SENSOR_S5_PORT  GPIOA

/* 电机驱动引脚 (L298N/TB6612 等常见驱动) */
/* 左电机 */
#define MOTOR_LEFT_IN1_PIN    GPIO_PIN_5
#define MOTOR_LEFT_IN1_PORT   GPIOA
#define MOTOR_LEFT_IN2_PIN    GPIO_PIN_6
#define MOTOR_LEFT_IN2_PORT   GPIOA
#define MOTOR_LEFT_PWM_PIN    GPIO_PIN_0
#define MOTOR_LEFT_PWM_PORT   GPIOB

/* 右电机 */
#define MOTOR_RIGHT_IN3_PIN   GPIO_PIN_7
#define MOTOR_RIGHT_IN3_PORT  GPIOA
#define MOTOR_RIGHT_IN4_PIN   GPIO_PIN_8
#define MOTOR_RIGHT_IN4_PORT  GPIOA
#define MOTOR_RIGHT_PWM_PIN   GPIO_PIN_1
#define MOTOR_RIGHT_PWM_PORT  GPIOB

/*  PWM 定时器 */
#define MOTOR_PWM_TIMER      TIM3

#endif /* HARDWARE_H */
