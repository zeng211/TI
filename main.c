/**
 * main.c
 * ----------------------------------------------------------------------
 * 作用: 主程序。
 *       - 10ms 硬件定时器中断: 计时 + 按键去抖 + 置控制周期标志
 *       - 状态机: 待机 -> 启动 -> 循迹 -> 减速 -> 爬行 -> 停车 -> 结果
 *       - 主循环: 每 10ms 跑一次状态机, 每 100ms 刷新一次 OLED
 *
 * 按键约定(在 SysConfig 中把启动按键命名为 START_BTN):
 *   START_BTN_PORT / START_BTN_PIN, 低电平有效(按下接地)
 *
 * 定时器约定(在 SysConfig 中配置 TIMG0, 周期 10ms, 并使能中断):
 *   中断处理函数名请与 SysConfig 中 "Interrupt Handler Name" 一致。
 *   下面默认使用 TIMG0_IRQHandler。
 * ----------------------------------------------------------------------
 */
#include "config.h"
#include "motor.h"
#include "tracking.h"
#include "oled.h"

/* ===================== 全局变量 ===================== */
volatile SystemState_t g_state        = STATE_IDLE;   /* 系统状态 */
volatile uint32_t      g_tick_10ms    = 0;            /* 10ms 节拍计数器(系统时间戳) */
volatile uint8_t       g_ctrl_flag    = 0;            /* 10ms 控制周期标志 */
volatile uint32_t      g_run_time     = 0;            /* 运行时间, 单位 0.01s */

/* 显示用缓存(状态机里更新,显示函数读取,避免重复计算) */
static float g_disp_offset = 0.0f;
static int   g_disp_pwm_l  = 0;
static int   g_disp_pwm_r  = 0;

/* 按键去抖 */
static volatile uint32_t g_btn_down_tick = 0;   /* 按键按下的起始 tick */
static volatile uint8_t  g_btn_pressed   = 0;   /* 已确认按下(去抖通过), 1=有效 */

/* 启停线检测状态 */
static uint8_t  g_stop_active   = 0;   /* 当前是否正处于"全黑"状态 */
static uint32_t g_stop_start_tick = 0; /* 进入全黑状态的起始 tick */
static uint8_t  g_left_start    = 0;   /* 是否已经离开起点线 */
static uint32_t g_leave_tick    = 0;   /* 离开起点判定的计时起点 */

/* 停车阶段计时 */
static uint32_t g_phase_tick    = 0;

/* ===================== 10ms 定时器中断 =====================
 * 在 SysConfig 中配置 TIMG0 -> 10ms 周期 -> 使能中断。
 * 若你把中断 handler 名字改成了别的(例如 TimerTick_IRQHandler),
 * 请把下面的函数名同步修改。 */
void TIMG0_IRQHandler(void)
{
    /* 切到 SysConfig 生成的中断实例宏,这里用 TIMER_TICK_INST 通用表示 */
    switch (DL_Timer_getInterruptStatus(TIMER_TICK_INST,
                                        DL_TIMER_INTERRUPT_ZERO_EVENT)) {
    case DL_TIMER_INTERRUPT_ZERO_EVENT:
        /* 清除中断标志 */
        DL_Timer_clearInterruptStatus(TIMER_TICK_INST,
                                      DL_TIMER_INTERRUPT_ZERO_EVENT);

        g_tick_10ms++;          /* 系统时间戳 +1 (10ms) */
        g_ctrl_flag = 1;        /* 通知主循环执行一次控制 */

        /* 仅在 RUNNING 阶段累计运行时间 */
        if (g_state == STATE_RUNNING) {
            g_run_time++;
        }

        /* ---- 按键扫描(轮询式去抖, 低电平有效) ---- */
        if ((DL_GPIO_readPins(START_BTN_PORT, START_BTN_PIN) & START_BTN_PIN) == 0) {
            /* 按键按下 */
            if (g_btn_down_tick == 0) {
                g_btn_down_tick = g_tick_10ms;
            } else if ((g_tick_10ms - g_btn_down_tick) >= 5 && !g_btn_pressed) {
                /* 持续 50ms 视为有效按下 */
                g_btn_pressed = 1;
            }
        } else {
            g_btn_down_tick = 0;
            g_btn_pressed   = 0;
        }
        break;
    default:
        break;
    }
}

/* ===================== 启停线检测(带确认时间) =====================
 * 返回 1 = 确认检测到启停线(持续全黑超过 START_STOP_CONFIRM_MS) */
static int DetectStartStopLine(void)
{
    if (Tracking_CheckStartStop()) {
        if (!g_stop_active) {
            g_stop_active    = 1;
            g_stop_start_tick = g_tick_10ms;
        } else {
            if ((g_tick_10ms - g_stop_start_tick) >= (START_STOP_CONFIRM_MS / TIMER_TICK_MS)) {
                return 1;   /* 确认 */
            }
        }
    } else {
        g_stop_active = 0;
    }
    return 0;
}

/* ===================== 状态机 ===================== */
static void StateMachine_Run(void)
{
    float offset;
    int   pid_out;
    int   pwm_l, pwm_r;
    uint8_t s[IR_SENSOR_NUM];
    int   black;

    switch (g_state) {

    /* ---------- 待机: 等待按键启动 ---------- */
    case STATE_IDLE:
        Motor_Stop();
        if (g_btn_pressed) {
            g_btn_pressed = 0;
            g_run_time    = 0;          /* 清零计时 */
            g_left_start  = 0;          /* 重置"已离开起点"标志 */
            g_stop_active = 0;
            g_leave_tick  = 0;
            Tracking_Init();            /* 清 PID 内部状态 */
            g_state = STATE_RUNNING;
        }
        break;

    /* ---------- 循迹行驶 ---------- */
    case STATE_RUNNING:
        offset  = Tracking_GetOffset();
        pid_out = Tracking_PIDCalc(offset);

        /* 差速控制:
           offset > 0 表示黑线偏右 -> 车需要右转 -> 左轮快、右轮慢
           pid_out > 0 表示同样含义,故:
              左轮 = 基础速度 + pid_out
              右轮 = 基础速度 - pid_out
           (如果你的车跑反了,把 + 和 - 对调即可) */
        pwm_l = MOTOR_BASE_SPEED + pid_out;
        pwm_r = MOTOR_BASE_SPEED - pid_out;
        Motor_SetSpeed(pwm_l, pwm_r);

        /* 记录显示用 */
        g_disp_offset = offset;
        g_disp_pwm_l  = pwm_l;
        g_disp_pwm_r  = pwm_r;

        /* 起点离开判定: 全部白底持续 LEAVE_START_MS */
        black = Tracking_ReadSensors(s);
        if (black == 0) {
            if (g_leave_tick == 0) {
                g_leave_tick = g_tick_10ms;
            } else if ((g_tick_10ms - g_leave_tick) >= (LEAVE_START_MS / TIMER_TICK_MS)) {
                g_left_start = 1;
            }
        } else {
            g_leave_tick = 0;
        }

        /* 终点检测: 仅在已离开起点后才认终点线 */
        if (g_left_start && DetectStartStopLine()) {
            g_state       = STATE_BRAKE;
            g_phase_tick  = g_tick_10ms;
            g_stop_active = 0;
        }
        break;

    /* ---------- 减速阶段 ---------- */
    case STATE_BRAKE:
        offset  = Tracking_GetOffset();
        pid_out = Tracking_PIDCalc(offset);
        pwm_l = MOTOR_BRAKE_SPEED + pid_out;
        pwm_r = MOTOR_BRAKE_SPEED - pid_out;
        Motor_SetSpeed(pwm_l, pwm_r);

        g_disp_offset = offset;
        g_disp_pwm_l  = pwm_l;
        g_disp_pwm_r  = pwm_r;

        if ((g_tick_10ms - g_phase_tick) >= (MOTOR_BRAKE_TIME_MS / TIMER_TICK_MS)) {
            g_state      = STATE_CREEP;
            g_phase_tick = g_tick_10ms;
        }
        break;

    /* ---------- 低速爬行(精停) ---------- */
    case STATE_CREEP:
        offset  = Tracking_GetOffset();
        pid_out = Tracking_PIDCalc(offset);
        pwm_l = MOTOR_CREEP_SPEED + pid_out;
        pwm_r = MOTOR_CREEP_SPEED - pid_out;
        Motor_SetSpeed(pwm_l, pwm_r);

        g_disp_offset = offset;
        g_disp_pwm_l  = pwm_l;
        g_disp_pwm_r  = pwm_r;

        if ((g_tick_10ms - g_phase_tick) >= (MOTOR_CREEP_TIME_MS / TIMER_TICK_MS)) {
            Motor_Stop();
            g_state = STATE_FINISHED;
        }
        break;

    /* ---------- 停车完成,显示结果 ---------- */
    case STATE_FINISHED:
        Motor_Stop();
        break;

    default:
        Motor_Stop();
        g_state = STATE_IDLE;
        break;
    }
}

/* ===================== 状态对应的状态文字 ===================== */
static const char *StatusString(void)
{
    switch (g_state) {
        case STATE_IDLE:      return "WAIT";
        case STATE_RUNNING:   return "GO!";
        case STATE_BRAKE:     return "BRK";
        case STATE_CREEP:     return "CRP";
        case STATE_FINISHED:  return "DONE";
        default:              return "ERR";
    }
}

/* ===================== 主函数 ===================== */
int main(void)
{
    uint32_t last_disp_tick = 0;

    /* SysConfig 生成的所有外设初始化(GPIO/PWM/Timer...) */
    SYSCFG_DL_init();

    /* 模块初始化 */
    Motor_Init();
    Tracking_Init();
    OLED_Init();
    OLED_Clear();

    /* 启用 10ms 定时器中断(中断号由 SysConfig 生成) */
    NVIC_EnableIRQ(TIMER_TICK_INST_INT_IRQN);

    /* 主循环 */
    while (1) {
        /* 每 10ms 执行一次状态机 */
        if (g_ctrl_flag) {
            g_ctrl_flag = 0;
            StateMachine_Run();
        }

        /* OLED 显示: 每 OLED_REFRESH_MS 刷新一次,避免闪烁 */
        if ((g_tick_10ms - last_disp_tick) >= (OLED_REFRESH_MS / TIMER_TICK_MS)) {
            last_disp_tick = g_tick_10ms;
            /* 运行时间从 0.01s 换算成秒 */
            float time_s = g_run_time / 100.0f;
            OLED_ShowMenu(g_state, time_s, g_disp_offset,
                          g_disp_pwm_l, g_disp_pwm_r, StatusString());
        }

        /* 没事做时进入低功耗,等中断唤醒 */
        __WFI();
    }
}
