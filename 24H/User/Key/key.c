/**
 * @file    key.c
 * @brief   按键驱动实现 (短按/长按, 轮询模式, 不依赖定时器)
 * @note    引脚已在 MX_GPIO_Init 中配置为上拉输入
 *          调用 Key_Tick() 即可, 自动使用 HAL_GetTick() 计时
 */

#include "key.h"

/* ========================== 按键状态机 =============================== */
typedef enum
{
    KEY_STATE_IDLE,     /* 空闲态 */
    KEY_STATE_DEBOUNCE, /* 消抖中 */
    KEY_STATE_PRESSED,  /* 已按下 */
    KEY_STATE_LONG      /* 已长按 */
} Key_State;

/* ========================== 按键数据结构 ============================= */
typedef struct
{
    uint8_t id;             /* 按键ID */
    GPIO_TypeDef *port;     /* GPIO端口 */
    uint16_t pin;           /* GPIO引脚 */
    Key_State state;        /* 当前状态 */
    uint32_t tick_start;    /* 进入当前状态的起始时间戳 */
    uint8_t short_event;    /* 短按事件缓存 */
    uint8_t long_event;     /* 长按事件缓存 */
    uint8_t long_triggered; /* 长按是否已触发 (防止重复) */
} Key_Handle;

/* ========================== 按键表 =================================== */
static Key_Handle g_keys[] = {
    {KEY_ID_1, KEY1_GPIO_Port, KEY1_Pin, KEY_STATE_IDLE, 0, 0, 0, 0},
    {KEY_ID_2, KEY2_GPIO_Port, KEY2_Pin, KEY_STATE_IDLE, 0, 0, 0, 0},
};
#define KEY_COUNT (sizeof(g_keys) / sizeof(g_keys[0]))

/* ========================== 读取按键电平 ============================= */
/* 上拉输入: 按下=低电平(0), 松开=高电平(1) */
#define KEY_IS_PRESSED(p) (HAL_GPIO_ReadPin((p)->port, (p)->pin) == GPIO_PIN_RESET)

/* ========================== 初始化 =================================== */
void Key_Init(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        g_keys[i].state = KEY_STATE_IDLE;
        g_keys[i].tick_start = 0;
        g_keys[i].short_event = 0;
        g_keys[i].long_event = 0;
        g_keys[i].long_triggered = 0;
    }
}

/* ========================== 轮询扫描 ================================= */
void Key_Tick(void)
{
    uint32_t now = HAL_GetTick();

    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        Key_Handle *k = &g_keys[i];
        uint8_t pressed = KEY_IS_PRESSED(k);

        switch (k->state)
        {
        case KEY_STATE_IDLE:
            if (pressed)
            {
                k->state = KEY_STATE_DEBOUNCE;
                k->tick_start = now;
            }
            break;

        case KEY_STATE_DEBOUNCE:
            if ((now - k->tick_start) >= KEY_DEBOUNCE_MS)
            {
                if (pressed)
                {
                    k->state = KEY_STATE_PRESSED;
                    k->tick_start = now;
                    k->long_triggered = 0;
                }
                else
                {
                    k->state = KEY_STATE_IDLE;
                }
            }
            break;

        case KEY_STATE_PRESSED:
            if (!pressed)
            {
                k->short_event = k->id;
                k->state = KEY_STATE_IDLE;
            }
            else if (!k->long_triggered && (now - k->tick_start) >= KEY_LONG_PRESS_MS)
            {
                k->long_event = k->id;
                k->long_triggered = 1;
                k->state = KEY_STATE_LONG;
            }
            break;

        case KEY_STATE_LONG:
            if (!pressed)
            {
                k->state = KEY_STATE_IDLE;
            }
            break;

        default:
            k->state = KEY_STATE_IDLE;
            break;
        }
    }
}

/* ========================== 获取事件 ================================= */
uint8_t Key_GetShortPress(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        if (g_keys[i].short_event)
        {
            uint8_t id = g_keys[i].short_event;
            g_keys[i].short_event = 0;
            return id;
        }
    }
    return 0;
}

uint8_t Key_GetLongPress(void)
{
    for (uint8_t i = 0; i < KEY_COUNT; i++)
    {
        if (g_keys[i].long_event)
        {
            uint8_t id = g_keys[i].long_event;
            g_keys[i].long_event = 0;
            return id;
        }
    }
    return 0;
}
