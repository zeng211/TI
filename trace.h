#ifndef TRACK_H
#define TRACK_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

//接线
//VCC  3.3V
//GND  GND
//  L2   PA17
//  L1   PB8
//  M    PB9
//  R1   PA24
//  R2   PA2



uint8_t get_gpio_state(GPIO_Regs *gpio_port, uint32_t gpio);
void track_get_value();
static int get_error(void);
void trace_process(void);
void trace_init(void);

#endif