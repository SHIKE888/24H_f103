/**
 * @file    key.h
 * @brief   按键驱动 (支持短按、长按检测, 轮询模式)
 * @note    KEY1(PA12, 上拉输入), KEY2(PA15, 上拉输入)
 *          按下 → 低电平, 松开 → 高电平
 *          Key_Scan() 需在主循环中周期调用 (建议20~50ms)
 *          或者由定时器中断调用 Key_Tick()
 */

#ifndef KEY_KEY_H_
#define KEY_KEY_H_

#include "main.h"

/* ========================== 按键ID =================================== */
#define KEY_ID_1 1 /* PA12 */
#define KEY_ID_2 2 /* PA15 */

/* ========================== 时间参数 (毫秒) ========================== */
#define KEY_DEBOUNCE_MS 20     /* 消抖时间 */
#define KEY_LONG_PRESS_MS 2000 /* 长按判定时间 */

/* ========================== 返回事件类型 ============================= */
#define KEY_EVENT_NONE 0
#define KEY_EVENT_SHORT 1
#define KEY_EVENT_LONG 2

/* ========================== 函数声明 ================================= */

void Key_Init(void);

/**
 * @brief 按键状态机扫描 (需在定时器中调用, 每ms一次)
 * @note  若无法提供定时器, 可在主循环调用 Key_Scan() 替代
 */
void Key_Tick(void);

/**
 * @brief 简易轮询版: 实时检测按键并消抖 (不依赖定时器)
 * @note  在主循环中调用, 带HAL_GetTick()计时, 建议每20~50ms调用一次
 */
void Key_Scan(void);

/**
 * @brief 获取按键短按事件
 * @return 按键ID (无事件返回0)
 */
uint8_t Key_GetShortPress(void);

/**
 * @brief 获取按键长按事件
 * @return 按键ID (无事件返回0)
 */
uint8_t Key_GetLongPress(void);

#endif /* KEY_KEY_H_ */
