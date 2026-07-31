#include "stm32f1xx_hal.h"
#include "hardware.h"
#include "infrared_sensor.h"
#include "line_follower.h"
#include "motor_driver.h"

/*
 * ============================================================
 *  五路红外循迹小车 - 主程序
 * 
 *  工作流程:
 *  1. 初始化所有模块
 *  2. 循环读取传感器
 *  3. 决策当前状态
 *  4. 控制电机执行
 * 
 *  硬件连接参考:
 *  - 5个红外传感器 TCRT5000 -> PA0~PA4
 *  - L298N/TB6612 驱动板   -> PA5~PA8 + PB0~PB1 (PWM)
 * ============================================================
 */

/* 函数声明 */
void SystemClock_Config(void);

/**
 * @brief  主函数 - 循迹主循环
 */
int main(void)
{
    /* ===== 1. HAL 库初始化 ===== */
    HAL_Init();
    SystemClock_Config();

    /* ===== 2. 各模块初始化 ===== */
    Infrared_Init();     /* 红外传感器 */
    Motor_Init();        /* 电机驱动  */

    /* ===== 3. 主循环 ===== */
    SensorData_t  sensor_data;     /* 传感器数据   */
    TrackState_t  track_state;     /* 循迹状态     */
    MotorSpeed_t  motor_speed;     /* 电机速度     */

    while (1)
    {
        /* Step 1: 读取五路红外传感器 */
        Infrared_ReadAll(&sensor_data);

        /* Step 2: 根据传感器数据决策 */
        track_state = LineFollower_Decide(&sensor_data);

        /* Step 3: 获取对应速度策略 */
        LineFollower_GetSpeeds(track_state, &motor_speed);

        /* Step 4: 更新电机输出 */
        Motor_Update(&motor_speed);

        /* Step 5: 短暂延时, 控制循环频率 (5ms ≈ 200Hz) */
        HAL_Delay(5);
    }
}

/**
 * @brief  系统时钟配置 (STM32F103 72MHz)
 *         如果使用 CubeMX 生成的工程，此函数会自动生成
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL9;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType           = RCC_CLOCKTYPE_HCLK
                                         | RCC_CLOCKTYPE_SYSCLK
                                         | RCC_CLOCKTYPE_PCLK1
                                         | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource        = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider       = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider      = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider      = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}
