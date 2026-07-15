/**
 * @file    trace.h
 * @brief   8路循迹传感器驱动 (低电平 = 识别到黑线)
 * @note    引脚定义由 CubeMX 生成于 main.h:
 *          trace0(PB12) ~ trace3(PB15), trace4(PA8) ~ trace7(PA11)
 *          已在 MX_GPIO_Init 中配置为输入, 无需额外初始化
 *
 *          ⚠️ 电平说明: 传感器模块输出经反相器(NOT门)处理,
 *             白底(反射强) → 传感器输出低 → 反相器输出高
 *             黑线(反射弱) → 传感器输出高 → 反相器输出低
 *             因此代码中 GPIO 读取后取反, 使得黑线=1, 白底=0
 */

#ifndef TRACE_TRACE_H_
#define TRACE_TRACE_H_

#include "main.h"

/* ---- 位掩码 ---- */
#define TRACE_MASK_ALL 0xFF
#define TRACE_MASK_LEFT 0xF0  /* 左侧4路: trace7~trace4 */
#define TRACE_MASK_RIGHT 0x0F /* 右侧4路: trace3~trace0 */

/* ---- 快速读取端口组 ---- */
#define Trace_Read_PortB() ((~(GPIOB->IDR >> 12)) & 0x0F) /* trace0~3 → 低4位 (取反) */
#define Trace_Read_PortA() ((~(GPIOA->IDR >> 8)) & 0x0F)  /* trace4~7 → 低4位 (取反) */

/* ---- 函数声明 ---- */
void Trace_Init(void);
uint8_t Trace_ReadAll(void);
int16_t Trace_GetDeviation(uint8_t threshold);

#endif /* TRACE_TRACE_H_ */
