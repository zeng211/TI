#include "motor.h"


//电机初始化
void motor_init(uint8_t motor_id)
{
    DL_GPIO_setPins(DC_MOTOR_STBY_PORT, DC_MOTOR_STBY_PIN);
    if(motor_id == 1)
    {
        DL_Timer_startCounter(PWMA_INST);
        DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
        DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMA_INST, 0, GPIO_PWMA_C0_IDX);
    }
    else if(motor_id == 2)
    {
        DL_Timer_startCounter(PWMA_INST);
        DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
        DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        DL_Timer_setCaptureCompareValue(PWMA_INST, 0, GPIO_PWMA_C1_IDX);
    }
    DL_Timer_startCounter(MOTOR_PID_INST);
    NVIC_EnableIRQ(MOTOR_PID_INST_INT_IRQN);
} 

//电机占空比设置
void motor_set_duty(uint8_t motor_id, uint32_t duty)
{   if(duty > 4000){
        duty = 4000;
}
    if(motor_id == 1){
        DL_Timer_setCaptureCompareValue(PWMA_INST, duty, GPIO_PWMA_C0_IDX);

    }
    else if(motor_id == 2){
        DL_Timer_setCaptureCompareValue(PWMA_INST, duty, GPIO_PWMA_C1_IDX);
    }
}

//direction: 0:停止，1 正转， 2 反转
void motor_set_direction(uint8_t motor_id, uint8_t direction)
{
    if(motor_id == 1){
        if(direction == 0){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 1){
            DL_GPIO_setPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
        else if(direction == 2){
            DL_GPIO_clearPins(DC_MOTOR_AIN1_PORT, DC_MOTOR_AIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_AIN2_PORT, DC_MOTOR_AIN2_PIN);
        }
    }
    else if(motor_id == 2){
        if(direction == 0){
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else if(direction == 1){
            DL_GPIO_setPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_clearPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
        else if(direction == 2){
            DL_GPIO_clearPins(DC_MOTOR_BIN1_PORT, DC_MOTOR_BIN1_PIN);
            DL_GPIO_setPins(DC_MOTOR_BIN2_PORT, DC_MOTOR_BIN2_PIN);
        }
    }
}

extern uint32_t counter_1_A;
extern uint32_t counter_1_B;
float speed_1 = 0;
float speed_2 = 0;


//电机测速
void calculate_speed(uint8_t motor_id)
{
    if (motor_id == 1) {
        speed_1 = (float)counter_1_A / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 20;//轮速 mm/s
        counter_1_A = 0;


    }
    if (motor_id == 2) {
        speed_2 = (float)counter_1_B / MOTOR_BIANMAQI * PI * MOTOR_WHEEL_D * 20;//轮速 mm/s
        counter_1_B = 0;
    }

}

float kp = 0.4;//比例系数：越大，响应速度越大，震荡越大
float ki = 0.707;//积分系数：越大震荡越小

uint16_t PWM_1_duty = 0;
uint16_t PWM_2_duty = 0;
float target_speed_1 = 0; //目标速度mm/s
float target_speed_2 = 0; 
float last_error_1 = 0; //上一次误差
float last_error_2 = 0; 
float current_error_1 = 0; //当前误差
float current_error_2 = 0;
//增量式PID公式
void DC_MOTOR_PID(uint8_t motor_id)
{
    float error_1;
    float error_2;
    if (motor_id == 1) {
        error_1 = target_speed_1 - speed_1;
        //根据误差调整PWM占空比
        //可以用简单的比例控制，也可以用PID控制，这里使用简单的PID控制
        current_error_1 = error_1;
        PWM_1_duty += (uint16_t)(kp * (current_error_1 - last_error_1) + ki * current_error_1);
        last_error_1 = current_error_1;
        motor_set_duty(motor_id, PWM_1_duty);
    }
    else if (motor_id == 2) {
        error_2 = target_speed_2 - speed_2;
        current_error_2 = error_2;
        PWM_2_duty += (uint16_t)(kp * (current_error_2 - last_error_2) + ki * current_error_1);
        last_error_2 = current_error_2;
        motor_set_duty(motor_id, PWM_2_duty);
    }
}

//电机PID中断服务函数
void MOTOR_PID_INST_IRQHandler()
{
    switch (DL_Timer_getPendingInterrupt(MOTOR_PID_INST))
    {
    case DL_TIMER_IIDX_LOAD:
        calculate_speed(1);
        DC_MOTOR_PID(1);
        calculate_speed(2);    
        DC_MOTOR_PID(2);   
        break;
        /* code */
    

    
    default:
        break;
    }
}