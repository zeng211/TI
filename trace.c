#include "line_follow.h"
#include "trace.h"
#include "motor.h"

// 循迹状态
static uint8_t follow_active = 0;

// 传感器权重：L1=-2, L2=-1, M=0, R1=+1, R2=+2
static const int8_t sensor_weight[5] = {-2, -1, 0, 1, 2};

// 循迹初始化
void trace_init(void)
{
    motor_init(1);
    motor_init(2);
    motor_set_direction(1, 1);   // 左轮正转
    motor_set_direction(2, 2);   // 右轮正转
    follow_active = 1;
}

/**
 * @brief 计算循迹偏差
 * @retval 偏差值，范围约 -200 ~ +200，0为居中
 */
static int get_track_error(void)
{
    int weighted_sum = 0;
    int active_count = 0;
    int i;

    // 读取传感器值（使用用户提供的 trace_get_value）
    trace_get_value();

    // 计算加权和
    for (i = 0; i < 5; i++)
    {
        if (trace_value[i] == 1)  // 检测到黑线
        {
            weighted_sum += sensor_weight[i];
            active_count++;
        }
    }

    // 没检测到线，保持直行
    if (active_count == 0)
    {
        return 0;
    }

    // 返回加权平均值 × 100
    return (weighted_sum * 100) / active_count;
}

/**
 * @brief 设置电机速度
 */
static void set_motor_speed(int left_duty, int right_duty)
{
    motor_set_duty(1, (uint16_t)left_duty);
    motor_set_duty(2, (uint16_t)right_duty);
}

/**
 * @brief 循迹主控制函数
 * 
 * 控制逻辑（P控制）：
 * - 偏差为0：小车居中，两轮同速
 * - 偏差为正(偏右)：右轮加速、左轮减速
 * - 偏差为负(偏左)：左轮加速、右轮减速
 */
void line_follow_run(void)
{
    int error;
    int adjust;
    int left_speed;
    int right_speed;

    if (!follow_active) return;

    // 1. 获取偏差
    error = get_track_error();

    // 2. 计算调整量
    adjust = error / TRACK_KP;

    // 限制范围
    if (adjust > TRACK_MAX_OFFSET) adjust = TRACK_MAX_OFFSET;
    if (adjust < -TRACK_MAX_OFFSET) adjust = -TRACK_MAX_OFFSET;

    // 3. 计算左右轮速度
    // 偏差为正(偏右) -> adjust为正 -> 左轮减速，右轮加速
    left_speed  = TRACK_BASE_SPEED - adjust;
    right_speed = TRACK_BASE_SPEED + adjust;

    // 4. 确保速度不为负
    if (left_speed < 0)  left_speed = 0;
    if (right_speed < 0) right_speed = 0;

    // 5. 设置电机
    set_motor_speed(left_speed, right_speed);
}

/**
 * @brief 停止循迹
 */
void line_follow_stop(void)
{
    follow_active = 0;
    motor_set_duty(1, 0);
    motor_set_duty(2, 0);
}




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


// 循迹状态
static uint8_t follow_active = 0;

// 传感器权重（L2最左=-2, L1左=-1, M中=0, R1右=+1, R2最右=+2）
static const int8_t sensor_weight[5] = {-2, -1, 0, 1, 2};

/**
 * @brief 循迹初始化
 */
void line_follow_init(void)
{
    motor_init(1);
    motor_init(2);
    motor_set_direction(1, 1);   // 左轮正转
    motor_set_direction(2, 2);   // 右轮正转
    follow_active = 1;
}

/**
 * @brief 读取传感器并计算偏差
 * @retval 偏差值，范围约 -200 ~ +200，0为居中
 */
static int get_track_error(void)
{
    int weighted_sum = 0;       // 加权总和
    int active_count = 0;       // 检测到黑线的传感器数量
    int i;

    // 读取所有传感器
    track_get_value();

    // 计算加权和
    for (i = 0; i < 5; i++)
    {
        if (track_value[i] == 1)  // 检测到黑线
        {
            weighted_sum += sensor_weight[i];
            active_count++;
        }
    }

    // 如果没有检测到黑线，返回一个默认偏差（保持直行或轻微偏置）
    if (active_count == 0)
    {
        return 0;  // 没检测到线，保持直行
    }

    // 返回加权平均值作为偏差
    // 乘以100放大，便于PID计算
    return (weighted_sum * 100) / active_count;
}

/**
 * @brief 设置电机速度
 * @param left_duty  左轮占空比
 * @param right_duty 右轮占空比
 */
static void set_motor_speed(int left_duty, int right_duty)
{
    motor_set_duty(1, (uint16_t)left_duty);
    motor_set_duty(2, (uint16_t)right_duty);
}

/**
 * @brief 循迹主控制函数
 * 
 * 控制逻辑（P控制）：
 * - 偏差为0：小车居中，两轮同速
 * - 偏差为正：小车偏右，右轮减速、左轮加速
 * - 偏差为负：小车偏左，左轮减速、右轮加速
 */
void line_follow_run(void)
{
    int error;          // 当前偏差
    int adjust;         // 调整量
    int left_speed;     // 左轮速度
    int right_speed;    // 右轮速度

    if (!follow_active) return;

    // 1. 获取偏差
    error = get_track_error();

    // 2. 计算调整量（P控制）
    adjust = error / TRACK_KP;

    // 限制调整范围
    if (adjust > TRACK_MAX_OFFSET) adjust = TRACK_MAX_OFFSET;
    if (adjust < -TRACK_MAX_OFFSET) adjust = -TRACK_MAX_OFFSET;

    // 3. 计算左右轮速度
    left_speed  = TRACK_BASE_SPEED - adjust;  // 偏差为正(偏右) -> adjust为正 -> 左轮减速
    right_speed = TRACK_BASE_SPEED + adjust;  // 偏差为正(偏右) -> adjust为正 -> 右轮加速

    // 4. 速度限制，确保不小于0
    if (left_speed < 0)  left_speed = 0;
    if (right_speed < 0) right_speed = 0;

    // 5. 设置电机速度
    set_motor_speed(left_speed, right_speed);
}

/**
 * @brief 停止循迹
 */
void line_follow_stop(void)
{
    follow_active = 0;
    motor_set_duty(1, 0);
    motor_set_duty(2, 0);
}
