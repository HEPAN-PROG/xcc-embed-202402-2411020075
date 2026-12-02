#ifndef __APP_H
#define __APP_H

/* PWM 呼吸灯实验（含拓展：按键调速）- 应用层接口
 * 接入方式：main.c 初始化后调用 app_init()，while(1) 中调用 app_process()。
 * K1 循环切换：常亮 -> 闪烁 -> 呼吸·快(约2s) -> 呼吸·慢(约4s) -> 常亮
 */
#include "main.h"

typedef enum {
    MODE_STEADY      = 0,   /* 0: 常亮  CCR1 = 800 */
    MODE_BLINK       = 1,   /* 1: 闪烁  每 500 ms 翻转 0/800，周期约 1 s */
    MODE_BREATH_FAST = 2,   /* 2: 呼吸·快  步长 4，完整周期约 2 s */
    MODE_BREATH_SLOW = 3    /* 3: 呼吸·慢  步长 2，完整周期约 4 s */
} led_mode_t;

void app_init(void);
void app_process(void);

#endif
