/* ============================================================
 * PWM 呼吸灯实验（拓展：按键调速）—— app.c
 * 板卡：STM32F407ZET6（PF6 -> LED L7 低电平点亮，PE0 -> K1 低有效）
 * 硬件分工：
 *   EXTI0(PE0)  ：捕获下降沿候选事件，回调只置标志
 *   TIM6        ：1 ms 应用节拍（更新中断维护 g_ms）
 *   主循环      ：取事件、1 ms 节拍消抖、模式切换、按时间条件更新 CCR1
 *   TIM10_CH1   ：10 kHz PWM，硬件自动输出，主循环只改比较值
 * 拓展功能：K1 四档循环 常亮 -> 闪烁 -> 呼吸·快(2s) -> 呼吸·慢(4s)
 *   调速只改呼吸步长（应用层参数），TIM10 的 PSC/ARR 与 PWM 频率不变。
 * 全工程只保留本文件中的两份 HAL 回调。
 * ============================================================ */
#include "app.h"
#include "stm32f4xx_hal.h"

extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim10;

/* ---------- CubeMX 生成的引脚标签兼容（无标签时用默认值） ---------- */
#ifndef KEY1_Pin
#define KEY1_Pin        GPIO_PIN_0
#endif
#ifndef KEY1_GPIO_Port
#define KEY1_GPIO_Port  GPIOE
#endif

/* ================= 呼吸速度参数（调速核心） =================
 * 呼吸完整周期 T = (CCR_MAX / 步长) × 更新间隔 × 2
 *   呼吸·快：步长 4 -> (800/4) × 5 ms × 2 = 2000 ms ≈ 2 s
 *   呼吸·慢：步长 2 -> (800/2) × 5 ms × 2 = 4000 ms ≈ 4 s
 *   如需 8 s 档：步长 1 -> (800/1) × 5 ms × 2 = 8000 ms ≈ 8 s
 * 等价改法（二选一，不可同时改）：固定步长 4，把更新间隔 5 ms 改 10 ms
 * 同样得到 4 s；两种改法都不动 TIM6 节拍与 TIM10 PWM 频率。
 * ============================================================ */
#define BREATH_UPDATE_MS   5u
#define BREATH_STEP_FAST   4u       /* 2 s 档步长 */
#define BREATH_STEP_SLOW   2u       /* 4 s 档步长 */

#define APP_FIXED_DUTY_TEST 0   /* 1 = 固定占空比测试模式（任务1），0 = 综合程序 */

#define MODE_COUNT         4u       /* 模式总数：常亮/闪烁/呼吸快/呼吸慢 */

#define CCR_MAX            800u     /* = ARR + 1，即 100% 有效占空比 */
#define CCR_STEADY         800u
#define BLINK_HALF_MS      500u     /* 闪烁翻转间隔 */
#define KEY_CONFIRM_MS     20u      /* 按下/释放确认时间 */

/* ---------- 共享变量（中断与主循环） ---------- */
static volatile uint8_t  key_event = 0;   /* 只表示“有候选事件”，不计数 */
static volatile uint32_t g_ms      = 0;   /* TIM6 维护的 1 ms 应用时间 */

/* ---------- 应用状态 ---------- */
static led_mode_t mode         = MODE_STEADY;
static uint16_t   ccr          = CCR_STEADY;
static uint16_t   breath_step  = BREATH_STEP_FAST;  /* 当前呼吸档位步长 */
static uint8_t    breath_dir   = 1;        /* 1 变亮 / 0 变暗 */
static uint8_t    blink_state  = 1;
static uint32_t   last_update  = 0;        /* 呼吸计时基准 */
static uint32_t   last_blink   = 0;        /* 闪烁计时基准 */

/* ---------- 按键状态机 ---------- */
typedef enum { KEY_IDLE, KEY_CHECK_DOWN, KEY_WAIT_RELEASE } key_state_t;
static key_state_t key_state   = KEY_IDLE;
static uint8_t     key_low_ms  = 0;
static uint8_t     key_high_ms = 0;
static uint32_t    last_sample = 0;       /* 保证 1 ms 节拍采样一次 */

static void apply_ccr(uint16_t v)
{
    /* PF6 已是 AF3 复用输出，只能改比较值，不能再用 GPIO 翻转 */
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, v);
}

/* ---------------- HAL 回调（全工程唯一一份） ---------------- */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        g_ms++;                       /* 1 ms 应用节拍 */
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == KEY1_Pin) {
        key_event = 1;                /* 只记录候选事件，不做消抖、不延时 */
    }
}

/* ---------------- 模式进入：重置亮度、方向、步长与计时基准 ---------------- */
static void mode_enter(led_mode_t m)
{
    uint32_t now = g_ms;
    mode = m;
    switch (m) {
    case MODE_STEADY:
        ccr = CCR_STEADY;
        break;
    case MODE_BLINK:                  /* 从亮开始，进入瞬间不灭灯 */
        ccr = CCR_MAX;
        blink_state = 1;
        last_blink  = now;
        break;
    case MODE_BREATH_FAST:            /* 快速呼吸：步长 4，约 2 s */
    case MODE_BREATH_SLOW:            /* 慢速呼吸：步长 2，约 4 s */
        breath_step = (m == MODE_BREATH_FAST) ? BREATH_STEP_FAST : BREATH_STEP_SLOW;
        ccr = 0;                      /* 从暗开始，先变亮 */
        breath_dir  = 1;
        last_update = now;
        break;
    default:
        break;
    }
    apply_ccr(ccr);
}

/* ---------------- 初始化 ---------------- */
void app_init(void)
{
    HAL_TIM_Base_Start_IT(&htim6);            /* 1 ms 节拍 */
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);/* 10 kHz PWM，普通输出无需 TIM10 中断 */
    mode_enter(MODE_STEADY);                  /* 上电默认常亮 */
    last_sample = g_ms;
}

/* ---------------- 主循环轮询处理 ---------------- */
#if APP_FIXED_DUTY_TEST
/* 任务1：固定占空比测试，每 3 s 顺序切换 0/200/400/800 并循环 */
void app_process(void)
{
    static const uint16_t tab[4] = {0, 200, 400, 800};
    static uint32_t last = 0;
    static uint8_t  i    = 0;
    if (g_ms - last >= 3000u) {
        last = g_ms;
        apply_ccr(tab[i]);
        i = (i + 1u) & 3u;
    }
}
#else
void app_process(void)
{
    /* 1) 短临界区取走候选事件，避免取走与新事件写入交错 */
    uint8_t ev = 0;
    __disable_irq();
    if (key_event) { key_event = 0; ev = 1; }
    __enable_irq();
    if (ev && key_state == KEY_IDLE) {
        key_state  = KEY_CHECK_DOWN;
        key_low_ms = 0;
    }

    /* 2) 以 1 ms 节拍采样 PE0，连续 20 ms 同电平才确认 */
    uint32_t now = g_ms;
    if (now != last_sample) {
        last_sample = now;
        uint8_t low = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET);
        switch (key_state) {
        case KEY_CHECK_DOWN:              /* 连续 20 ms 低 -> 确认按下，切换一次 */
            if (low) {
                if (++key_low_ms >= KEY_CONFIRM_MS) {
                    mode_enter((led_mode_t)((mode + 1u) % MODE_COUNT));  /* 四档循环 */
                    key_state = KEY_WAIT_RELEASE;
                    key_high_ms = 0;
                }
            } else {
                key_low_ms = 0;           /* 抖动打断则重新计 */
            }
            break;
        case KEY_WAIT_RELEASE:            /* 连续 20 ms 高 -> 确认释放，允许下次按下 */
            if (!low) {
                if (++key_high_ms >= KEY_CONFIRM_MS) {
                    key_state = KEY_IDLE;
                }
            } else {
                key_high_ms = 0;
            }
            break;
        default:
            break;
        }
    }

    /* 3) 灯效：基于时间条件更新 CCR1，无阻塞延时，保证按键随时可响应 */
    now = g_ms;
    switch (mode) {
    case MODE_STEADY:
        break;
    case MODE_BLINK:
        if (now - last_blink >= BLINK_HALF_MS) {
            last_blink  = now;
            blink_state ^= 1u;
            ccr = blink_state ? CCR_MAX : 0u;
            apply_ccr(ccr);
        }
        break;
    case MODE_BREATH_FAST:                /* 两个呼吸档共用同一逻辑，只差步长 */
    case MODE_BREATH_SLOW:
        if (now - last_update >= BREATH_UPDATE_MS) {
            last_update = now;
            if (breath_dir) {
                ccr += breath_step;
                if (ccr >= CCR_MAX) { ccr = CCR_MAX; breath_dir = 0; }
            } else {
                if (ccr > breath_step) ccr -= breath_step;
                else { ccr = 0; breath_dir = 1; }
            }
            apply_ccr(ccr);
        }
        break;
    default:
        break;
    }
}
#endif
