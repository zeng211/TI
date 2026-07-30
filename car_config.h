/**
 * @file    car_config.h
 * @brief   小车全局配置头文件 - 所有引脚、参数、宏定义集中管理
 * @note    修改此文件即可调整硬件引脚和控制参数，无需改动其他源文件
 */

#ifndef CAR_CONFIG_H_
#define CAR_CONFIG_H_

/* ============================================================
 * 1. 硬件平台选择
 * ============================================================ */
#define MSPM0_PLATFORM          1   /* 使用 MSPM0G3507 平台 */

/* ============================================================
 * 2. 电机驱动引脚定义 (TB6612)
 *    TB6612引脚说明:
 *      PWMA - 左电机PWM
 *      AIN1 - 左电机方向1
 *      AIN2 - 左电机方向2
 *      PWMB - 右电机PWM
 *      BIN1 - 右电机方向1
 *      BIN2 - 右电机方向2
 *      STBY - 待机使能 (可选，接高电平常通)
 * ============================================================ */

/* 左电机 PWM 引脚 - 使用 TimerA0 CCP0 */
#define MOTOR_LEFT_PWM_PORT     (GPIOA)
#define MOTOR_LEFT_PWM_PIN      (DL_GPIO_PIN_0)     /* PA0 - TimerA0_CCP0 */

/* 左电机方向引脚 */
#define MOTOR_LEFT_DIR1_PORT    (GPIOA)
#define MOTOR_LEFT_DIR1_PIN     (DL_GPIO_PIN_1)     /* PA1 - AIN1 */

#define MOTOR_LEFT_DIR2_PORT    (GPIOA)
#define MOTOR_LEFT_DIR2_PIN     (DL_GPIO_PIN_2)     /* PA2 - AIN2 */

/* 右电机 PWM 引脚 - 使用 TimerA0 CCP1 */
#define MOTOR_RIGHT_PWM_PORT    (GPIOA)
#define MOTOR_RIGHT_PWM_PIN     (DL_GPIO_PIN_3)     /* PA3 - TimerA0_CCP1 */

/* 右电机方向引脚 */
#define MOTOR_RIGHT_DIR1_PORT   (GPIOA)
#define MOTOR_RIGHT_DIR1_PIN    (DL_GPIO_PIN_4)     /* PA4 - BIN1 */

#define MOTOR_RIGHT_DIR2_PORT   (GPIOA)
#define MOTOR_RIGHT_DIR2_PIN    (DL_GPIO_PIN_5)     /* PA5 - BIN2 */

/* TB6612 STBY使能引脚 (可选，不用时悬空或接高) */
#define MOTOR_STBY_PORT         (GPIOA)
#define MOTOR_STBY_PIN          (DL_GPIO_PIN_6)     /* PA6 - STBY */

/* ============================================================
 * 3. 红外循迹传感器引脚 (5路 TCRT5000)
 *    传感器从左到右编号: S1 S2 S3 S4 S5
 *    S3为正中间，用于确定中心偏差
 *    输出电平: 0=检测到黑线, 1=白底
 * ============================================================ */

/* 传感器数量 */
#define TRACK_SENSOR_COUNT      5

/* 传感器引脚定义 (从左到右) */
#define TRACK_SENSOR1_PORT      (GPIOB)
#define TRACK_SENSOR1_PIN       (DL_GPIO_PIN_0)     /* PB0 - 最左 */

#define TRACK_SENSOR2_PORT      (GPIOB)
#define TRACK_SENSOR2_PIN       (DL_GPIO_PIN_1)     /* PB1 - 左 */

#define TRACK_SENSOR3_PORT      (GPIOB)
#define TRACK_SENSOR3_PIN       (DL_GPIO_PIN_2)     /* PB2 - 中间 */

#define TRACK_SENSOR4_PORT      (GPIOB)
#define TRACK_SENSOR4_PIN       (DL_GPIO_PIN_3)     /* PB3 - 右 */

#define TRACK_SENSOR5_PORT      (GPIOB)
#define TRACK_SENSOR5_PIN       (DL_GPIO_PIN_4)     /* PB4 - 最右 */

/* 传感器引脚数组 - 方便循环读取 [左→右] */
#define TRACK_SENSOR_PORT_ARRAY {TRACK_SENSOR1_PORT, TRACK_SENSOR2_PORT, TRACK_SENSOR3_PORT, TRACK_SENSOR4_PORT, TRACK_SENSOR5_PORT}
#define TRACK_SENSOR_PIN_ARRAY  {TRACK_SENSOR1_PIN, TRACK_SENSOR2_PIN, TRACK_SENSOR3_PIN, TRACK_SENSOR4_PIN, TRACK_SENSOR5_PIN}

/* 传感器权重 (用于计算偏差，从左到右分别为 -2, -1, 0, 1, 2) */
#define TRACK_SENSOR_WEIGHTS    {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f}

/* 传感器电平定义 (0=黑, 1=白) */
#define SENSOR_BLACK            0
#define SENSOR_WHITE            1

/* ============================================================
 * 4. OLED 显示引脚 (I2C软件模拟)
 * ============================================================ */
#define OLED_SCL_PORT           (GPIOC)
#define OLED_SCL_PIN            (DL_GPIO_PIN_0)     /* PC0 - I2C SCL */

#define OLED_SDA_PORT           (GPIOC)
#define OLED_SDA_PIN            (DL_GPIO_PIN_1)     /* PC1 - I2C SDA */

#define OLED_SSD1306_ADDR       0x3C    /* SSD1306 从机地址 */

/* ============================================================
 * 5. 按键引脚
 * ============================================================ */
#define KEY_START_PORT          (GPIOC)
#define KEY_START_PIN           (DL_GPIO_PIN_2)     /* PC2 - 启动按键 */

/* ============================================================
 * 6. 定时器配置
 * ============================================================ */
#define TIMER_CLOCK_HZ          32000000UL  /* TimerA时钟频率 32MHz */
#define TIMER_PERIOD_MS         10          /* 定时中断周期 10ms */
#define TIMER_TICKS_PER_MS      (TIMER_CLOCK_HZ / 1000U)  /* 每毫秒定时器tick数 */

/* PWM 频率配置 */
#define MOTOR_PWM_FREQ_HZ       20000UL     /* PWM频率 20kHz (人耳听不到) */
#define MOTOR_PWM_PERIOD_TICKS  (TIMER_CLOCK_HZ / MOTOR_PWM_FREQ_HZ)  /* PWM周期tick数 */

/* ============================================================
 * 7. PID 控制参数 (位置式PID)
 *    根据实际车况调整，先从小值开始试
 * ============================================================ */
#define PID_KP                  0.8f    /* 比例系数 - 控制响应速度 */
#define PID_KI                  0.1f    /* 积分系数 - 消除稳态误差 */
#define PID_KD                  0.3f    /* 微分系数 - 抑制超调振荡 */

/* PID 输出限幅 (PWM变化范围) */
#define PID_OUTPUT_MAX          5000    /* 最大PWM输出值 */
#define PID_OUTPUT_MIN         -5000    /* 最小PWM输出值 */
#define PID_INTEGRAL_MAX        1000    /* 积分项限幅，防止积分饱和 */

/* ============================================================
 * 8. 基础行驶速度
 * ============================================================ */
#define BASE_SPEED              4000    /* 基础PWM速度 (0-PERIOD) */

/* ============================================================
 * 9. 启停线检测与停车参数
 * ============================================================ */

/* 停车触发条件: 同时检测到黑线的传感器数量 >= 此阈值即判定为启停线 */
#define STOP_LINE_THRESHOLD     4       /* 5路中4路检测到黑线 */

/* 停车过程速度参数 */
#define STOP_SPEED_DECEL        2000    /* 减速阶段速度 */
#define STOP_SPEED_CREEP        1500    /* 低速爬行速度 */

/* 停车过程时间参数 (单位: ms) */
#define STOP_DECEL_TIME_MS      300     /* 减速阶段持续时间 */
#define STOP_CREEP_TIME_MS      200     /* 低速爬行阶段持续时间 */

/* ============================================================
 * 10. 系统状态定义
 * ============================================================ */
typedef enum {
    STATE_IDLE = 0,        /* 待机状态 */
    STATE_STARTING,        /* 按键启动中 */
    STATE_TRACKING,        /* 循迹行驶中 */
    STATE_DETECT_STOP,     /* 检测到启停线 */
    STATE_STOPPING,        /* 减速停车中 */
    STATE_STOPPED,         /* 已停车 */
    STATE_FINISH           /* 完成，显示结果 */
} SystemState_t;

/* ============================================================
 * 11. 常用宏
 * ============================================================ */
#define constrain(x, min, max)   ((x)<(min)?(min):((x)>(max)?(max):(x)))
#define abs(x)                   ((x)>=0?(x):-(x))

#endif /* CAR_CONFIG_H_ */
