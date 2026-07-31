#include "line_follow.h"
#include "track.h"
#include "motor.h"

// 循迹状态
static uint8_t follow_active = 0;

// 传感器权重：L1=-2, L2=-1, M=0, R1=+1, R2=+2
static const int8_t sensor_weight[5] = {-2, -1, 0, 1, 2};

/**
 * @brief 循迹初始化
 */
void line_follow_init(void)
{
    motor_init(1);
    motor_init(2);
    motor_set_direction(1, 2);   // 电机1为右轮，方向2
    motor_set_direction(2, 1);   // 电机2为左轮，方向1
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
 * @param left_duty  左轮占空比（电机2）
 * @param right_duty 右轮占空比（电机1）
 */
static void set_motor_speed(int left_duty, int right_duty)
{
    motor_set_duty(1, (uint16_t)right_duty);  // 电机1为右轮
    motor_set_duty(2, (uint16_t)left_duty);   // 电机2为左轮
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
