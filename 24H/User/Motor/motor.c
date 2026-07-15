/**
 * @file    motor.c
 * @brief   TB6612 双路电机驱动实现
 * @note    TIM3_CH3(PB0)=MAPWM, TIM3_CH4(PB1)=MBPWM
 *          电机方向: MA1(PA1)/MA2(PA2), MB1(PA3)/MB2(PA4)
 */

#include "motor.h"
#include "tim.h"

/* 绝对值宏 */
#define ABS(x) ((x) < 0 ? -(x) : (x))

/* ========================== 限幅函数 ================================= */
static int32_t clamp(int32_t val, int32_t min, int32_t max)
{
    if (val < min)
        return min;
    if (val > max)
        return max;
    return val;
}

/* ========================== 初始化 =================================== */
void Motor_Init(void)
{
    /* CH1/CH2 PWM 通道配置 (CubeMX 未为 TIM2 重映射通道生成此段) */
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); /* PA15 → 电机A PWM */
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); /* PB3  → 电机B PWM */

    Motor_Stop();
}

/* ========================== 电机 A =================================== */
void MotorA_SetSpeed(int32_t speed)
{
    if (speed > 0)
    {
        MotorA_CW();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, clamp(speed, PWM_MIN_DUTY, PWM_MAX_DUTY));
    }
    else if (speed < 0)
    {
        MotorA_CCW();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, clamp(-speed, PWM_MIN_DUTY, PWM_MAX_DUTY));
    }
    else
    {
        MotorA_Stop();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    }
}

/* ========================== 电机 B =================================== */
void MotorB_SetSpeed(int32_t speed)
{
    if (speed > 0)
    {
        MotorB_CW();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, clamp(speed, PWM_MIN_DUTY, PWM_MAX_DUTY));
    }
    else if (speed < 0)
    {
        MotorB_CCW();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, clamp(-speed, PWM_MIN_DUTY, PWM_MAX_DUTY));
    }
    else
    {
        MotorB_Stop();
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    }
}

/* ========================== 双电机 =================================== */
void Motor_SetSpeed(int32_t speedA, int32_t speedB)
{
    MotorA_SetSpeed(speedA);
    MotorB_SetSpeed(speedB);
}

void Motor_Stop(void)
{
    MotorA_Stop();
    MotorB_Stop();
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
}

/* 编码器脉冲值即 PWM 占空比 (0~PWM_MAX_DUTY 范围自动限幅) */
