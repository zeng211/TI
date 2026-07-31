#include "line_follow.h"
#include "track.h"
#include "motor.h"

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
