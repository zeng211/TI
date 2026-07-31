#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

// 循迹相关常量
#define TRACK_BASE_SPEED    3000    // 基础速度
#define TRACK_MAX_OFFSET    2000    // 最大转向补偿
#define TRACK_KP            500     // 比例系数（P控制）

// 循迹初始化
void line_follow_init(void);

// 循迹主函数（在主循环中调用）
void line_follow_run(void);

// 停止循迹
void line_follow_stop(void);

#endif
