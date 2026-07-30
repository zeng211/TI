/**
 * @file    tracking.c
 * @brief   红外循迹与PID控制模块实现
 * @note    5路TCRT5000循迹，位置式PID差速控制
 *
 * 硬件连接:
 *   S1(最左) -> PB0
 *   S2(左)   -> PB1
 *   S3(中间) -> PB2
 *   S4(右)   -> PB3
 *   S5(最右) -> PB4
 *
 * 传感器输出: 0=检测到黑线, 1=白底(TCRT5000模块直接输出数字)
 *
 * 偏移量计算方法:
 *   使用加权平均法，只有检测到黑线的传感器参与计算
 *   权重从左到右: -2, -1, 0, 1, 2
 *   最终归一化到 -1.0 ~ +1.0
 */

#include "tracking.h"
#include "motor.h"
#include "ti_msp_dl_config.h"

/* ============================================================
 * 内部变量
 * ============================================================ */
static TrackData_t track_data;  /* 循迹数据 */

/* 传感器端口和引脚数组 (实际读取时使用) */
static const GPIO_Regs* track_ports[TRACK_SENSOR_COUNT] = {
    TRACK_SENSOR_PORT_ARRAY
};
static const uint32_t track_pins[TRACK_SENSOR_COUNT] = {
    TRACK_SENSOR_PIN_ARRAY
};

/* 传感器权重数组 (从左到右) */
static const float track_weights[TRACK_SENSOR_COUNT] = {
    TRACK_SENSOR_WEIGHTS
};

/* ============================================================
 * TRACKING_Init
 * @brief  初始化循迹模块
 *         配置所有5路红外传感器为数字输入模式
 *         默认使用内部下拉电阻 (传感器未接时读0)
 * ============================================================ */
void TRACKING_Init(void)
{
    /* 配置每个传感器引脚为数字输入 */
    for (uint8_t i = 0; i < TRACK_SENSOR_COUNT; i++) {
        DL_GPIO_initDigitalInputFeatures(
            track_ports[i],
            track_pins[i],
            DL_GPIO_INVERSION_DISABLE,       /* 不反转 */
            DL_GPIO_RESISTOR_PULL_DOWN       /* 内部下拉 (根据实际电路调整) */
        );
    }

    /* 初始化数据结构 */
    for (uint8_t i = 0; i < TRACK_SENSOR_COUNT; i++) {
        track_data.sensor_raw[i] = SENSOR_WHITE;  /* 初始化为白底 */
    }
    track_data.offset = 0.0f;
    track_data.last_offset = 0.0f;
    track_data.integral = 0.0f;
    track_data.left_pwm = 0;
    track_data.right_pwm = 0;
    track_data.black_count = 0;
}

/* ============================================================
 * TRACKING_ReadSensors
 * @brief  读取所有5路传感器的原始状态
 *         0 = 检测到黑线 (传感器红外接收管未收到反射光)
 *         1 = 白底 (传感器红外接收管收到反射光)
 *
 * 注意: TCRT5000的DO引脚在检测到黑线时输出低电平(0)
 *       因为黑色吸收红外线，反射光弱，比较器输出低
 * ============================================================ */
void TRACKING_ReadSensors(void)
{
    track_data.black_count = 0;

    for (uint8_t i = 0; i < TRACK_SENSOR_COUNT; i++) {
        /* 读取GPIO输入状态 */
        uint32_t pin_state = DL_GPIO_readPins(track_ports[i], track_pins[i]);

        if (pin_state == track_pins[i]) {
            /* 引脚为高电平 -> 白底 */
            track_data.sensor_raw[i] = SENSOR_WHITE;
        } else {
            /* 引脚为低电平 -> 黑线 */
            track_data.sensor_raw[i] = SENSOR_BLACK;
            track_data.black_count++;  /* 黑线计数+1 */
        }
    }
}

/* ============================================================
 * TRACKING_CalcOffset
 * @brief  计算黑线归一化偏移量
 * @return -1.0(最左) ~ 0(居中) ~ +1.0(最右)
 *
 * 算法说明 (加权平均法):
 *   1. 找出所有检测到黑线的传感器
 *   2. 计算加权和: Σ(权重) [只有检测到黑线的位置参与]
 *   3. 计算归一化: offset = 加权和 / (有效数量 * 最大权重)
 *      - 只有中间1个传感器: offset = 0 (居中)
 *      - 只有最左传感器: offset = -2/2 = -1.0
 *      - 只有最右传感器: offset = 2/2 = +1.0
 *
 * 特殊情况:
 *   - 没有传感器检测到黑线 (全部白): 使用上次值，保持方向
 *   - 所有传感器检测到黑线 (全黑): 后续由停车逻辑处理
 * ============================================================ */
float TRACKING_CalcOffset(void)
{
    int8_t active_count = 0;     /* 检测到黑线的传感器数量 */
    float weighted_sum = 0.0f;   /* 加权和 */

    /* 遍历所有传感器 */
    for (uint8_t i = 0; i < TRACK_SENSOR_COUNT; i++) {
        if (track_data.sensor_raw[i] == SENSOR_BLACK) {
            /* 该传感器检测到黑线，加入加权计算 */
            weighted_sum += track_weights[i];
            active_count++;
        }
    }

    /* 特殊情况处理 */
    if (active_count == 0) {
        /* 无黑线: 小车可能偏离轨道，保持上次方向修正 */
        /* 可以选择保持最后值或用最大修正 */
        track_data.last_offset = track_data.offset;
        /* 如果持续丢失黑线，则使用极值修正 */
        return track_data.offset * 1.1f;  /* 稍微加大修正力度 */
    }

    /* 计算归一化偏移量 */
    float max_weight = 2.0f;  /* 最大绝对权重值 */
    track_data.offset = weighted_sum / ((float)active_count * max_weight);

    /* 限幅到 [-1.0, +1.0] */
    track_data.offset = constrain(track_data.offset, -1.0f, 1.0f);

    return track_data.offset;
}

/* ============================================================
 * TRACKING_PID_Calculate
 * @brief  位置式PID计算
 * @param  offset: 归一化偏移量 (-1.0 ~ +1.0)
 * @return PWM修正值 (负数=左减速/右加速，正数=左加速/右减速)
 *
 * 位置式PID:
 *   u(k) = Kp * e(k) + Ki * Σe + Kd * (e(k) - e(k-1))
 *
 * 这里误差e = offset (偏离中心的程度)
 * 输出是差速修正量:
 *   左侧减速修正 -output
 *   右侧加速修正 +output
 *
 * 注意: output的符号表示:
 *   正offset(偏右): output > 0 -> 左慢右快 -> 修正向右
 *   负offset(偏左): output < 0 -> 左快右慢 -> 修正向左
 * ============================================================ */
int16_t TRACKING_PID_Calculate(float offset)
{
    float error = offset;  /* 当前误差 = 偏移量 */
    float derivative = 0.0f;
    float output = 0.0f;

    /* 1. 微分项: 当前误差变化率 */
    derivative = error - track_data.last_offset;

    /* 2. 积分项累积 (带限幅，防止积分饱和) */
    track_data.integral += error;
    if (track_data.integral > PID_INTEGRAL_MAX) {
        track_data.integral = PID_INTEGRAL_MAX;
    } else if (track_data.integral < -PID_INTEGRAL_MAX) {
        track_data.integral = -PID_INTEGRAL_MAX;
    }

    /* 3. PID计算 */
    output = PID_KP * error + PID_KI * track_data.integral + PID_KD * derivative;

    /* 4. 更新上一次误差 */
    track_data.last_offset = error;

    /* 5. 放大到PWM修正值范围并限幅 */
    /* offset范围 -1.0~+1.0，放大5000倍作为PWM修正 */
    int16_t pwm_output = (int16_t)(output * 5000.0f);
    pwm_output = constrain(pwm_output, PID_OUTPUT_MIN, PID_OUTPUT_MAX);

    return pwm_output;
}

/* ============================================================
 * TRACKING_Process
 * @brief  循迹主控制函数
 * @note   在主循环中周期性调用 (10ms周期)
 *
 * 执行流程:
 *   1. 读取传感器原始值
 *   2. 计算归一化偏移量
 *   3. PID计算得到差速修正量
 *   4. 输出左右轮PWM
 *
 * 差速控制逻辑:
 *   left_speed  = BASE_SPEED - pid_output  (偏右时左减速)
 *   right_speed = BASE_SPEED + pid_output  (偏右时右加速)
 *   这样实现了转向修正
 * ============================================================ */
void TRACKING_Process(void)
{
    /* 1. 读取传感器 */
    TRACKING_ReadSensors();

    /* 2. 计算偏移量 */
    float offset = TRACKING_CalcOffset();

    /* 3. PID计算 */
    int16_t pid_output = TRACKING_PID_Calculate(offset);

    /* 4. 差速计算: 左右轮PWM = 基础速度 ± PID输出 */
    int32_t left_speed = BASE_SPEED - pid_output;
    int32_t right_speed = BASE_SPEED + pid_output;

    /* 5. 限幅 (PWM值不能为负或超过最大值) */
    /* 注意: 这里允许负值实现倒车修正，但通常循迹中不使用 */
    if (left_speed > MOTOR_PWM_PERIOD_TICKS) {
        left_speed = MOTOR_PWM_PERIOD_TICKS;
    }
    if (right_speed > MOTOR_PWM_PERIOD_TICKS) {
        right_speed = MOTOR_PWM_PERIOD_TICKS;
    }
    if (left_speed < 0) {
        left_speed = 0;
    }
    if (right_speed < 0) {
        right_speed = 0;
    }

    /* 6. 更新数据结构 (用于显示) */
    track_data.left_pwm = (int16_t)left_speed;
    track_data.right_pwm = (int16_t)right_speed;

    /* 7. 输出到电机 */
    MOTOR_SetSpeed(left_speed, right_speed);
}

/* ============================================================
 * TRACKING_DetectStopLine
 * @brief  检测启停线
 * @return 1=检测到启停线, 0=未检测到
 *
 * 启停线判定:
 *   当检测到黑线的传感器数量 >= STOP_LINE_THRESHOLD
 *   说明小车已经到达终点停车线
 * ============================================================ */
uint8_t TRACKING_DetectStopLine(void)
{
    /* 确保传感器已读取 */
    TRACKING_ReadSensors();

    if (track_data.black_count >= STOP_LINE_THRESHOLD) {
        return 1;  /* 检测到启停线 */
    }
    return 0;
}

/* ============================================================
 * TRACKING_StopControl
 * @brief  停车过程控制
 * @param  stage: 0=减速阶段, 1=低速爬行阶段, 2=完全停止
 *
 * 停车策略 (分三阶段):
 *   Stage 0 (减速):  以较低速度继续前进 (STOP_SPEED_DECEL)
 *                    持续时间 STOP_DECEL_TIME_MS
 *   Stage 1 (爬行):  以最低速度前进 (STOP_SPEED_CREEP)
 *                    持续时间 STOP_CREEP_TIME_MS
 *   Stage 2 (停止):  电机完全停止
 *
 * 这样设计的原因:
 *   - 直接停止会导致惯性冲过停车线
 *   - 减速+爬行可以精确控制停车位置
 *   - 两阶段时间参数可根据实际调整
 *
 * 注意: 此函数应在定时器中断中周期性调用
 *       由 main.c 中的状态机控制阶段切换
 * ============================================================ */
void TRACKING_StopControl(uint8_t stage)
{
    switch (stage) {
        case 0:
            /* 减速阶段: 匀速减速前进 */
            MOTOR_SetSpeed(STOP_SPEED_DECEL, STOP_SPEED_DECEL);
            break;

        case 1:
            /* 低速爬行阶段: 最小速度前进 */
            MOTOR_SetSpeed(STOP_SPEED_CREEP, STOP_SPEED_CREEP);
            break;

        case 2:
            /* 完全停止 */
            MOTOR_StopAll();
            break;

        default:
            MOTOR_StopAll();
            break;
    }
}

/* ============================================================
 * TRACKING_ResetPID
 * @brief  重置PID参数
 * @note   每次开始新循迹前调用，清除积分项和历史误差
 * ============================================================ */
void TRACKING_ResetPID(void)
{
    track_data.offset = 0.0f;
    track_data.last_offset = 0.0f;
    track_data.integral = 0.0f;
    track_data.left_pwm = 0;
    track_data.right_pwm = 0;
}

/* ============================================================
 * TRACKING_GetData
 * @brief  获取当前循迹数据指针 (供OLED显示使用)
 * @return 循迹数据结构指针
 * ============================================================ */
TrackData_t* TRACKING_GetData(void)
{
    return &track_data;
}
