#include "line_follow.h"
#include "track.h"
#include "motor.h"

// 引用 track.c 中的传感器数据
extern uint8_t track_value[5];

// 循迹运行标志
static uint8_t running = 0;

// =====================================================
//  循迹状态机核心逻辑
//
//  传感器布局（从左到右）：
//    track_value[1]=L2(最左)  [0]=L1(左)  [2]=M(中)  [3]=R1(右)  [4]=R2(最右)
//
//  传感器值：1=检测到黑线，0=未检测到
//
//  小车偏右 → 左侧传感器亮 → 需要左转纠正
//  小车偏左 → 右侧传感器亮 → 需要右转纠正
// =====================================================

/**
 * @brief 根据传感器值判断当前循迹状态
 * 
 * 状态定义：
 *  0 = 丢线（全黑或全白）
 *  1 = 居中直行
 *  2 = 轻微偏右 → 左转修正
 *  3 = 严重偏右 → 左转修正（反转左轮）
 *  4 = 轻微偏左 → 右转修正
 *  5 = 严重偏左 → 右转修正（反转右轮）
 */
static uint8_t get_state(void)
{
    uint8_t L1 = track_value[0];   // 左
    uint8_t L2 = track_value[1];   // 最左
    uint8_t M  = track_value[2];   // 中
    uint8_t R1 = track_value[3];   // 右
    uint8_t R2 = track_value[4];   // 最右

    // 全白（没检测到线）或全黑（可能在十字路口）
    if (L2==0 && L1==0 && M==0 && R1==0 && R2==0) return 0;
    if (L2==1 && L1==1 && M==1 && R1==1 && R2==1) return 0;

    // 居中：中间传感器亮（可能同时L1或R1也亮）
    if (M == 1)
    {
        // 左右两边都没亮，纯居中
        if (L1==0 && L2==0 && R1==0 && R2==0) return 1;

        // 左边亮了 → 说明偏右了，需要左转
        if (L1==1 || L2==1)
        {
            if (L2==1) return 3;   // 严重偏右
            return 2;               // 轻微偏右
        }

        // 右边亮了 → 说明偏左了，需要右转
        if (R1==1 || R2==1)
        {
            if (R2==1) return 5;   // 严重偏左
            return 4;               // 轻微偏左
        }

        return 1; // 默认居中
    }

    // M不亮，说明线已经偏离中心较远

    // 左侧检测到线 → 偏右
    if (L2==1 || L1==1)
    {
        if (L2==1) return 3;       // 严重偏右
        return 2;                   // 轻微偏右
    }

    // 右侧检测到线 → 偏左
    if (R1==1 || R2==1)
    {
        if (R2==1) return 5;       // 严重偏左
        return 4;                   // 轻微偏左
    }

    return 0; // 理论上不会到这里
}

/**
 * @brief 根据状态设置电机速度
 * @param state 循迹状态
 */
static void apply_state(uint8_t state)
{
    switch (state)
    {
        case 0: // 丢线 → 停车
            motor_set_duty(1, SPEED_STOP);
            motor_set_duty(2, SPEED_STOP);
            break;

        case 1: // 居中 → 直行
            motor_set_duty(1, SPEED_STRAIGHT);
            motor_set_duty(2, SPEED_STRAIGHT);
            break;

        case 2: // 轻微偏右 → 左转（左轮慢，右轮快）
            motor_set_duty(1, SPEED_SLOW);
            motor_set_duty(2, SPEED_FAST);
            break;

        case 3: // 严重偏右 → 急左转（左轮反转，右轮快）
            motor_set_duty(1, SPEED_REVERSE);
            motor_set_duty(2, SPEED_FAST);
            break;

        case 4: // 轻微偏左 → 右转（左轮快，右轮慢）
            motor_set_duty(1, SPEED_FAST);
            motor_set_duty(2, SPEED_SLOW);
            break;

        case 5: // 严重偏左 → 急右转（左轮快，右轮反转）
            motor_set_duty(1, SPEED_FAST);
            motor_set_duty(2, SPEED_REVERSE);
            break;

        default: // 未知状态 → 停车
            motor_set_duty(1, SPEED_STOP);
            motor_set_duty(2, SPEED_STOP);
            break;
    }
}

// =====================================================
//  对外接口
// =====================================================

/**
 * @brief 循迹初始化
 *        在 main() 中调用一次
 */
void line_follow_init(void)
{
    motor_init(1);
    motor_init(2);
    motor_set_direction(1, 1);   // 左轮方向
    motor_set_direction(2, 2);   // 右轮方向
    running = 1;
}

/**
 * @brief 循迹主函数
 *        在 while(1) 中循环调用
 */
void line_follow_run(void)
{
    uint8_t state;

    if (!running) return;

    // 1. 读取传感器
    track_get_value();

    // 2. 判断当前状态
    state = get_state();

    // 3. 执行对应动作
    apply_state(state);
}

/**
 * @brief 停止循迹
 */
void line_follow_stop(void)
{
    running = 0;
    motor_set_duty(1, SPEED_STOP);
    motor_set_duty(2, SPEED_STOP);
}
