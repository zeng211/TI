#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

// ============== 速度参数（可调） ==============
#define SPEED_STRAIGHT   3000    // 直行速度
#define SPEED_SLOW       1500    // 减速侧速度（转弯时）
#define SPEED_FAST       3500    // 加速侧速度（转弯时）
#define SPEED_REVERSE    2000    // 反转侧速度（急转弯时）
#define SPEED_STOP       0       // 停车速度

// ============== 循迹接口 ==============
void line_follow_init(void);     // 初始化（在main里调用一次）
void line_follow_run(void);      // 循迹主循环（在while(1)里调用）
void line_follow_stop(void);     // 停止循迹

#endif
