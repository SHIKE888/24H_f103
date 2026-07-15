/**
 * @file    trace.h
 * @brief   8路循迹传感器驱动 (高电平 = 识别到黑线)
 * @note    引脚定义由 CubeMX 生成于 main.h:
 *          trace0(PB12) ~ trace3(PB15), trace4(PA8) ~ trace7(PA11)
 *          已在 MX_GPIO_Init 中配置为输入, 无需额外初始化
 */

#ifndef TRACE_TRACE_H_
#define TRACE_TRACE_H_

#include "main.h"

/* ---- 位掩码 ---- */
#define TRACE_MASK_ALL 0xFF
#define TRACE_MASK_LEFT 0xF0  /* 左侧4路: trace7~trace4 */
#define TRACE_MASK_RIGHT 0x0F /* 右侧4路: trace3~trace0 */

/* ---- 快速读取端口组 ---- */
#define Trace_Read_PortB() ((GPIOB->IDR >> 12) & 0x0F) /* trace0~3 → 低4位 */
#define Trace_Read_PortA() ((GPIOA->IDR >> 8) & 0x0F)  /* trace4~7 → 低4位 */

/* ---- 函数声明 ---- */
void Trace_Init(void);
uint8_t Trace_ReadAll(void);
int16_t Trace_GetDeviation(uint8_t threshold);

#endif /* TRACE_TRACE_H_ */
