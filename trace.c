#include "trace.h"
#include "motor.h"

#define BASE_SPEED      2000   // 基础 PWM 占空比（0~5000）
#define KP              100    // 比例系数
#define MAX_CORRECTION  1000   // 最大修正量
#define ACTIVE_LEVEL    0      // 1: 黑线为高电平；0: 黑线为低电平

uint8_t trace_value[] = {0, 0, 0, 0, 0};

uint8_t get_gpio_state(GPIO_Regs *gpio_port, uint32_t gpio) {
    uint32_t high_bits = DL_GPIO_readPins(gpio_port, gpio); //0x00000040 0b01000000 PB6 0~31
    if((high_bits & gpio) != 0) return 1;
    else return 0;
}

void trace_get_value()
{
    trace_value[0] = get_gpio_state(TRACE_SENSOR_L1_PORT, TRACE_SENSOR_L1_PIN);
    trace_value[1] = get_gpio_state(TRACE_SENSOR_L2_PORT, TRACE_SENSOR_L2_PIN);
    trace_value[2] = get_gpio_state(TRACE_SENSOR_M_PORT, TRACE_SENSOR_M_PIN);
    trace_value[3] = get_gpio_state(TRACE_SENSOR_R1_PORT, TRACE_SENSOR_R1_PIN);
    trace_value[4] = get_gpio_state(TRACE_SENSOR_R2_PORT, TRACE_SENSOR_R2_PIN);
}



// 传感器位置权重（从左到右 L2, L1, M, R1, R2）
static const int8_t weight[5] = {-2, -1, 0, 1, 2};

// 计算位置偏差（正值偏右，负值偏左）
static int get_error(void) {
    int error = 0;
    int total = 0;
    uint8_t val[5];

    // 读取传感器原始值并转换为有效逻辑电平
    trace_get_value();
    for (int i = 0; i < 5; i++) {
        val[i] = (trace_value[i] == ACTIVE_LEVEL) ? 1 : 0;
        total += val[i];
        error += val[i] * weight[i];
    }

    // 完全脱离赛道：执行特殊处理（返回一个较大的偏差让车旋转）
    if (total == 0) {
        // 这里返回一个固定值，例如 -5 或 +5，取决于期望旋转方向
        // 我们设为 -5，使车向左旋转（可根据实际调整）
        return -5;
    }

    return error;  // 范围通常为 -6 ~ 6
}

void trace_process(void) {
    int error = get_error();

    // 比例控制：计算速度修正量
    int correction = (int)(KP * error / 2.0);  // error 最大约 ±6
    if (correction > MAX_CORRECTION) correction = MAX_CORRECTION;
    if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;

    int left_speed  = BASE_SPEED + correction;
    int right_speed = BASE_SPEED - correction;

    // 限幅 ( PWM 范围为 0~4000)
    if (left_speed > 4000) left_speed = 4000;
    if (left_speed < 0)    left_speed = 0;
    if (right_speed > 4000) right_speed = 4000;
    if (right_speed < 0)   right_speed = 0;

    // 设置电机方向和速度（假设 motor_set_direction 第二个参数 1=正转）
    motor_set_direction(1, 1);
    motor_set_direction(2, 2);
    motor_set_duty(1, left_speed);
    motor_set_duty(2, right_speed);
}

void trace_init(void) {
    motor_init(1);
    motor_init(2);   
    target_speed_1 = 200;
    target_speed_2 = 200;
    motor_set_direction(1,1);
    motor_set_direction(2,2);
}

