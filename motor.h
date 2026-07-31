#ifndef MOTOR_H
#define MOTOR_H

#define PI 3.14
//编码器线数
#define MOTOR_BIANMAQI 260
//轮胎直径 mm
#define MOTOR_WHEEL_D 64

    //3507   TB6612
    //PB24 <-->STBY
    //PA8<-->AIN1
    //PA9<-->AIN2
    //PA12<-->PWMA
    //GND<-->GND
    //3.3V<-->VCC
    //
    //PB18<-->BIN1
    //PA7<-->BIN2
    //PA13<-->PWMB


    //TB6612   电源模块
    //VM       7.4V
    //GND      GND
    

    //TB6612   直流电机
    //AO1<--> M-
    //AO2<--> M+  
    //BO1<--> M-
    //BO2<--> M+
    //GND<--> GND    


    //所有GND共地

    //G3507   直流电机
    //PA21  - AA
    //PA22  - AB
    //PB19  - BA
    //PB20  - BB
    //3V3   - VCC
    //GND   - GND
    

#include "ti_msp_dl_config.h"



extern float target_speed_1 ; //目标速度mm/s
extern float target_speed_2 ; 

void motor_init(uint8_t motor_id);
void motor_set_duty(uint8_t motor_id, uint32_t duty);
void motor_set_direction(uint8_t motor_id, uint8_t direction);

#endif