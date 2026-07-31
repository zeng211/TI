#include "infrared_sensor.h"
#include "hardware.h"

/*
 * ============================================================
 *  五路红外传感器实现
 * ============================================================
 */

/**
 * @brief  初始化五路红外传感器 (配置为 GPIO 输入，上拉)
 *         TCRT5000 等模块输出低电平表示检测到黑线
 */
void Infrared_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 使能 GPIOA 时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* 配置 5 个传感器引脚为输入模式 */
    GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;    /* 上拉，默认高电平 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    /* S1: PA0 */
    GPIO_InitStruct.Pin = SENSOR_S1_PIN;
    HAL_GPIO_Init(SENSOR_S1_PORT, &GPIO_InitStruct);

    /* S2: PA1 */
    GPIO_InitStruct.Pin = SENSOR_S2_PIN;
    HAL_GPIO_Init(SENSOR_S2_PORT, &GPIO_InitStruct);

    /* S3: PA2 */
    GPIO_InitStruct.Pin = SENSOR_S3_PIN;
    HAL_GPIO_Init(SENSOR_S3_PORT, &GPIO_InitStruct);

    /* S4: PA3 */
    GPIO_InitStruct.Pin = SENSOR_S4_PIN;
    HAL_GPIO_Init(SENSOR_S4_PORT, &GPIO_InitStruct);

    /* S5: PA4 */
    GPIO_InitStruct.Pin = SENSOR_S5_PIN;
    HAL_GPIO_Init(SENSOR_S5_PORT, &GPIO_InitStruct);
}

/**
 * @brief  读取五路传感器的状态
 * @param  data: 存放读取结果的结构体指针
 * 
 *         raw_value 各位含义:
 *         bit4  bit3  bit2  bit1  bit0
 *         S5     S4    S3    S2    S1
 *         (1=检测到黑线, 0=没检测到)
 */
void Infrared_ReadAll(SensorData_t *data)
{
    uint8_t i;
    uint8_t pin_list[SENSOR_COUNT] = {
        SENSOR_S1_PIN, SENSOR_S2_PIN, SENSOR_S3_PIN,
        SENSOR_S4_PIN, SENSOR_S5_PIN
    };
    GPIO_TypeDef *port_list[SENSOR_COUNT] = {
        SENSOR_S1_PORT, SENSOR_S2_PORT, SENSOR_S3_PORT,
        SENSOR_S4_PORT, SENSOR_S5_PORT
    };

    data->raw_value = 0;

    for (i = 0; i < SENSOR_COUNT; i++)
    {
        /* 读取每个引脚: 低电平(0)表示检测到黑线 */
        if (HAL_GPIO_ReadPin(port_list[i], pin_list[i]) == GPIO_PIN_RESET)
        {
            data->state[i] = 1;  /* 检测到黑线 */
            data->raw_value |= (1 << i);  /* 设置对应位 */
        }
        else
        {
            data->state[i] = 0;  /* 未检测到 */
        }
    }
}

/**
 * @brief  计算加权位置值 - 用于判断偏差方向
 * 
 *         权重分配 (传感器位置 → 权重值):
 *         S1(最左) = -2
 *         S2(左)   = -1
 *         S3(中间) =  0
 *         S4(右)   =  1
 *         S5(最右) =  2
 * 
 *         返回值范围: -10 ~ +10
 *         负值=偏左，正值=偏右，0=居中
 */
uint8_t Infrared_GetWeightedPosition(SensorData_t *data)
{
    int8_t  weight[SENSOR_COUNT] = {-2, -1, 0, 1, 2};
    int16_t sum = 0;
    uint8_t i;

    for (i = 0; i < SENSOR_COUNT; i++)
    {
        if (data->state[i])
        {
            sum += weight[i];
        }
    }

    return (uint8_t)(sum + 10);  /* 转换为无符号方便使用，范围 0~20，10=居中 */
}

/**
 * @brief  检查是否检测到循迹线
 * @retval 1=至少一路检测到, 0=全部未检测到
 */
uint8_t Infrared_IsLineDetected(SensorData_t *data)
{
    return (data->raw_value != 0);
}
