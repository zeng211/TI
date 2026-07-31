#include "motor_driver.h"
#include "hardware.h"

/* PWM 句柄 */
static TIM_HandleTypeDef htim3;

/*
 * ============================================================
 *  电机驱动实现
 * ============================================================
 */

/**
 * @brief  初始化电机驱动 (GPIO方向引脚 + PWM)
 */
void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    TIM_OC_InitTypeDef OC_InitStruct = {0};

    /* 使能时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    /* ===== 1. 配置方向控制引脚 (PA5, PA6, PA7, PA8) ===== */
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    /* 左电机 IN1 (PA5) */
    GPIO_InitStruct.Pin = MOTOR_LEFT_IN1_PIN;
    HAL_GPIO_Init(MOTOR_LEFT_IN1_PORT, &GPIO_InitStruct);

    /* 左电机 IN2 (PA6) */
    GPIO_InitStruct.Pin = MOTOR_LEFT_IN2_PIN;
    HAL_GPIO_Init(MOTOR_LEFT_IN2_PORT, &GPIO_InitStruct);

    /* 右电机 IN3 (PA7) */
    GPIO_InitStruct.Pin = MOTOR_RIGHT_IN3_PIN;
    HAL_GPIO_Init(MOTOR_RIGHT_IN3_PORT, &GPIO_InitStruct);

    /* 右电机 IN4 (PA8) */
    GPIO_InitStruct.Pin = MOTOR_RIGHT_IN4_PIN;
    HAL_GPIO_Init(MOTOR_RIGHT_IN4_PORT, &GPIO_InitStruct);

    /* ===== 2. 配置 PWM 引脚 (PB0=TIM3_CH3, PB1=TIM3_CH4) ===== */
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    /* 左电机 PWM (PB0) */
    GPIO_InitStruct.Pin = MOTOR_LEFT_PWM_PIN;
    HAL_GPIO_Init(MOTOR_LEFT_PWM_PORT, &GPIO_InitStruct);

    /* 右电机 PWM (PB1) */
    GPIO_InitStruct.Pin = MOTOR_RIGHT_PWM_PIN;
    HAL_GPIO_Init(MOTOR_RIGHT_PWM_PORT, &GPIO_InitStruct);

    /* ===== 3. 配置 TIM3 为 PWM 模式 ===== */
    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 71;     /* 72MHz/72 = 1MHz */
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 1000;   /* PWM 频率 = 1MHz/1000 = 1kHz */
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim3);

    /* CH3 (PB0) - 左电机 PWM */
    OC_InitStruct.OCMode     = TIM_OCMODE_PWM1;
    OC_InitStruct.OCPolarity = TIM_OCPOLARITY_HIGH;
    OC_InitStruct.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim3, &OC_InitStruct, TIM_CHANNEL_3);

    /* CH4 (PB1) - 右电机 PWM */
    HAL_TIM_PWM_ConfigChannel(&htim3, &OC_InitStruct, TIM_CHANNEL_4);

    /* ===== 4. 启动 PWM ===== */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);  /* 左 */
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);  /* 右 */

    /* ===== 5. 初始停车 ===== */
    Motor_StopAll();
}

/**
 * @brief  设置左电机速度
 * @param  speed: 速度值 (0~1000, 对应占空比 0%~100%)
 */
void Motor_SetLeftSpeed(uint16_t speed)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, speed);
}

/**
 * @brief  设置右电机速度
 * @param  speed: 速度值 (0~1000, 对应占空比 0%~100%)
 */
void Motor_SetRightSpeed(uint16_t speed)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, speed);
}

/**
 * @brief  设置左电机方向
 */
void Motor_SetLeftDirection(MotorDir_t dir)
{
    switch (dir)
    {
        case MOTOR_DIR_FWD:
            HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, GPIO_PIN_RESET);
            break;
        case MOTOR_DIR_REV:
            HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, GPIO_PIN_SET);
            break;
        case MOTOR_DIR_STOP:
        default:
            /* 刹车: IN1=IN2=0 或 IN1=IN2=1 */
            HAL_GPIO_WritePin(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, GPIO_PIN_RESET);
            break;
    }
}

/**
 * @brief  设置右电机方向
 */
void Motor_SetRightDirection(MotorDir_t dir)
{
    switch (dir)
    {
        case MOTOR_DIR_FWD:
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN3_PORT, MOTOR_RIGHT_IN3_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN4_PORT, MOTOR_RIGHT_IN4_PIN, GPIO_PIN_RESET);
            break;
        case MOTOR_DIR_REV:
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN3_PORT, MOTOR_RIGHT_IN3_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN4_PORT, MOTOR_RIGHT_IN4_PIN, GPIO_PIN_SET);
            break;
        case MOTOR_DIR_STOP:
        default:
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN3_PORT, MOTOR_RIGHT_IN3_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_RIGHT_IN4_PORT, MOTOR_RIGHT_IN4_PIN, GPIO_PIN_RESET);
            break;
    }
}

/**
 * @brief  停车
 */
void Motor_StopAll(void)
{
    Motor_SetLeftDirection(MOTOR_DIR_STOP);
    Motor_SetRightDirection(MOTOR_DIR_STOP);
    Motor_SetLeftSpeed(0);
    Motor_SetRightSpeed(0);
}

/**
 * @brief  根据循迹速度数据更新电机
 * @param  speed: 目标速度
 */
void Motor_Update(MotorSpeed_t *speed)
{
    /* 默认前进方向 */
    Motor_SetLeftDirection(MOTOR_DIR_FWD);
    Motor_SetRightDirection(MOTOR_DIR_FWD);

    /* 特殊情况: 差速转向时, 低速侧可以设为停止或反转 */
    /* 这里简单处理: 直接用给定速度 */

    Motor_SetLeftSpeed(speed->left_speed);
    Motor_SetRightSpeed(speed->right_speed);
}
