/**
 * @file    motor.h
 * @brief   TB6612 双路电机驱动 (PWM + 方向控制)
 * @note    TIM2_CH1(PA15)=MAPWM, TIM2_CH2(PB3)=MBPWM (TIM2 部分重映射)
 *          MA1(PA1)/MA2(PA2) → 电机A, MB1(PA3)/MB2(PA4) → 电机B
 */

#ifndef MOTOR_MOTOR_H_
#define MOTOR_MOTOR_H_

#include "main.h"

/* ============================ PWM 范围 ============================ */
/* CubeMX 配置 TIM2->Period=7199, 占空比 0~7199                     */
#define PWM_MAX_DUTY 7199
#define PWM_MIN_DUTY 0

/* 编码器脉冲值直接用作 PWM 占空比 (0~7199) */

/* ============================= 方向宏 ============================== */
/* TB6612 真值表:
 *   IN1=1, IN2=0 → CW  (正转)
 *   IN1=0, IN2=1 → CCW (反转)
 *   IN1=0, IN2=0 → STOP (停止)
 *   IN1=1, IN2=1 → BRAKE (刹车)
 *
 * 注: CW/CCW 方向取决于电机接线, 可根据实际调整
 * ====================================================================== */

/* --- 电机 A (MA1=PA1, MA2=PA2) --- */
#define MotorA_CW()                                                \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MA1_GPIO_Port, MA1_Pin, GPIO_PIN_SET);   \
        HAL_GPIO_WritePin(MA2_GPIO_Port, MA2_Pin, GPIO_PIN_RESET); \
    } while (0)
#define MotorA_CCW()                                               \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MA1_GPIO_Port, MA1_Pin, GPIO_PIN_RESET); \
        HAL_GPIO_WritePin(MA2_GPIO_Port, MA2_Pin, GPIO_PIN_SET);   \
    } while (0)
#define MotorA_Stop()                                              \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MA1_GPIO_Port, MA1_Pin, GPIO_PIN_RESET); \
        HAL_GPIO_WritePin(MA2_GPIO_Port, MA2_Pin, GPIO_PIN_RESET); \
    } while (0)
#define MotorA_Brake()                                           \
    do                                                           \
    {                                                            \
        HAL_GPIO_WritePin(MA1_GPIO_Port, MA1_Pin, GPIO_PIN_SET); \
        HAL_GPIO_WritePin(MA2_GPIO_Port, MA2_Pin, GPIO_PIN_SET); \
    } while (0)

/* --- 电机 B (MB1=PA3, MB2=PA4) --- 注: 接线方向与A反, CW/CCW对调 */
#define MotorB_CW()                                                \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MB1_GPIO_Port, MB1_Pin, GPIO_PIN_RESET); \
        HAL_GPIO_WritePin(MB2_GPIO_Port, MB2_Pin, GPIO_PIN_SET);   \
    } while (0)
#define MotorB_CCW()                                               \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MB1_GPIO_Port, MB1_Pin, GPIO_PIN_SET);   \
        HAL_GPIO_WritePin(MB2_GPIO_Port, MB2_Pin, GPIO_PIN_RESET); \
    } while (0)
#define MotorB_Stop()                                              \
    do                                                             \
    {                                                              \
        HAL_GPIO_WritePin(MB1_GPIO_Port, MB1_Pin, GPIO_PIN_RESET); \
        HAL_GPIO_WritePin(MB2_GPIO_Port, MB2_Pin, GPIO_PIN_RESET); \
    } while (0)
#define MotorB_Brake()                                           \
    do                                                           \
    {                                                            \
        HAL_GPIO_WritePin(MB1_GPIO_Port, MB1_Pin, GPIO_PIN_SET); \
        HAL_GPIO_WritePin(MB2_GPIO_Port, MB2_Pin, GPIO_PIN_SET); \
    } while (0)

/* =========================== 函数声明 ================================ */

/**
 * @brief 初始化电机 GPIO 和 PWM (PB0=MAPWM, PB1=MBPWM via TIM3_CH3/CH4)
 * @note  TIM3 已在 CubeMX 中配置为编码器+PWM模式, 此处启动 PWM 输出
 */
void Motor_Init(void);

/**
 * @brief 设置电机 A 速度和方向
 * @param speed  速度值
 *   >0  → 正转, duty = speed (限制 ≤ PWM_MAX_DUTY)
 *   <0  → 反转, duty = |speed| (限制 ≤ PWM_MAX_DUTY)
 *   =0  → 停止
 */
void MotorA_SetSpeed(int32_t speed);

/**
 * @brief 设置电机 B 速度和方向
 * @param speed  同 MotorA_SetSpeed
 */
void MotorB_SetSpeed(int32_t speed);

/**
 * @brief 同时设置两个电机速度
 * @param speedA  电机A速度
 * @param speedB  电机B速度
 */
void Motor_SetSpeed(int32_t speedA, int32_t speedB);

/**
 * @brief 停止两个电机
 */
void Motor_Stop(void);

/**
 * @brief 编码器速度 → PWM 占空比映射
 * @param enc_speed  编码器速度值 (脉冲/采样周期)
 * @return int32_t   带符号 PWM 占空比 (-PWM_MAX_DUTY ~ +PWM_MAX_DUTY)
 * @note  0→0, ENCODER_MAX_SPEED→PWM_MAX_DUTY, 超过则饱和
 */
int32_t SpeedToPWM(int32_t enc_speed);

#endif /* MOTOR_MOTOR_H_ */
