#include "line_follower.h"

/*
 * ============================================================
 *  循迹逻辑实现
 * 
 *  决策规则(简单易懂版):
 * 
 *  传感器状态 ->  动作:
 *  ------------------------------------------------------
 *  全部检测到 (11111) ->  停车 (十字/终点)
 *  S1=1      (00001) ->  大幅右转
 *  S1+S2=1   (00011) ->  小幅右转  
 *  S2=1      (00010) ->  小幅右转
 *  S3=1      (00100) ->  直行
 *  S4=1      (01000) ->  小幅左转
 *  S4+S5=1   (11000) ->  小幅左转
 *  S5=1      (10000) ->  大幅左转
 *  全部未检测 (00000) ->  丢线, 保持上次方向或停车
 * ============================================================
 */

/**
 * @brief  根据传感器数据决策当前循迹状态
 * @param  data: 五路传感器数据
 * @retval TrackState_t 当前状态
 */
TrackState_t LineFollower_Decide(SensorData_t *data)
{
    uint8_t raw = data->raw_value;

    /* 全部检测到 (十字/终点) */
    if (raw == 0x1F)  /* 11111 */
    {
        return TRACK_STOP;
    }

    /* 丢线 - 什么都没检测到 */
    if (raw == 0x00)  /* 00000 */
    {
        return TRACK_LOST;
    }

    /* 根据加权位置判断偏差 */
    uint8_t pos = Infrared_GetWeightedPosition(data);

    /* pos 范围: 0~20, 10=居中 */
    /* 计算偏差值: -10 ~ +10 */
    int8_t error = (int8_t)pos - 10;

    if (error == 0)
    {
        /* 居中 - 直行 */
        return TRACK_FWD;
    }
    else if (error > 0 && error <= 2)
    {
        /* 偏右一点 */
        return TRACK_RIGHT_SMALL;
    }
    else if (error > 2)
    {
        /* 严重偏右 */
        return TRACK_RIGHT_BIG;
    }
    else if (error < 0 && error >= -2)
    {
        /* 偏左一点 */
        return TRACK_LEFT_SMALL;
    }
    else
    {
        /* 严重偏左 */
        return TRACK_LEFT_BIG;
    }
}

/**
 * @brief  根据循迹状态获取电机速度
 * @param  state: 当前循迹状态
 * @param  speed: 存放速度的结构体指针
 */
void LineFollower_GetSpeeds(TrackState_t state, MotorSpeed_t *speed)
{
    /*
     *  速度策略:
     *  - 正常直行: 左右都 800 (满速1000)
     *  - 小幅修正: 减速一侧，加速另一侧 (差速转向)
     *  - 大幅修正: 更强烈的差速
     *  - 丢线: 停车 (或可以改成原地旋转找线)
     */
    switch (state)
    {
        case TRACK_FWD:
            speed->left_speed  = 800;
            speed->right_speed = 800;
            break;

        case TRACK_LEFT_SMALL:
            /* 偏左了，右转一点: 左轮慢，右轮快 */
            speed->left_speed  = 600;
            speed->right_speed = 900;
            break;

        case TRACK_LEFT_BIG:
            /* 严重偏左，大幅右转: 左轮很慢甚至反转，右轮快 */
            speed->left_speed  = 400;
            speed->right_speed = 950;
            break;

        case TRACK_RIGHT_SMALL:
            /* 偏右了，左转一点: 左轮快，右轮慢 */
            speed->left_speed  = 900;
            speed->right_speed = 600;
            break;

        case TRACK_RIGHT_BIG:
            /* 严重偏右，大幅左转: 左轮快，右轮很慢甚至反转 */
            speed->left_speed  = 950;
            speed->right_speed = 400;
            break;

        case TRACK_LOST:
            /* 丢线: 减速直行或停车，实际中可改成旋转找线 */
            speed->left_speed  = 0;
            speed->right_speed = 0;
            break;

        case TRACK_STOP:
        default:
            /* 停车 */
            speed->left_speed  = 0;
            speed->right_speed = 0;
            break;
    }
}
