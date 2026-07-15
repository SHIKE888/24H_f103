/**
 * @file    track.c
 * @brief   8路循迹小车控制实现
 */

#include "track.h"
#include "motor.h"
#include "trace.h"

#include <string.h>

#define TRACK_BASE_PWM_DEFAULT 1200
#define TRACK_SEARCH_PWM_DEFAULT 900
#define TRACK_TURN_LIMIT_DEFAULT 1600
#define TRACK_LINE_KP_DEFAULT 0.45f
#define TRACK_LINE_KI_DEFAULT 0.0f
#define TRACK_LINE_KD_DEFAULT 0.18f
#define TRACK_LINE_ALPHA_DEFAULT 0.25f

TrackCtrl g_track;

static int32_t clamp_i32(int32_t value, int32_t min, int32_t max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

static int16_t trace_calc_error(uint8_t trace_status, uint8_t *black_count)
{
    static const int16_t weights[8] = {
        3000, 1000, 500, 0,
        0, -500, -1000, -3000};

    int32_t sum = 0;
    uint8_t count = 0;

    for (uint8_t i = 0; i < 8; i++)
    {
        if (trace_status & (1U << i))
        {
            sum += weights[i];
            count++;
        }
    }

    if (black_count != NULL)
    {
        *black_count = count;
    }

    if (count == 0)
    {
        return -32768;
    }

    if (count >= 7)
    {
        return 0;
    }

    return (int16_t)(sum / (int32_t)count);
}

void Track_Init(void)
{
    memset(&g_track, 0, sizeof(g_track));
    g_track.state = TRACK_IDLE;
    g_track.base_pwm = TRACK_BASE_PWM_DEFAULT;
    g_track.search_pwm = TRACK_SEARCH_PWM_DEFAULT;
    g_track.turn_limit = TRACK_TURN_LIMIT_DEFAULT;

    PID_Init(&g_track.pid_line, TRACK_LINE_KP_DEFAULT, TRACK_LINE_KI_DEFAULT, TRACK_LINE_KD_DEFAULT, (float)g_track.turn_limit);
    PID_SetAlpha(&g_track.pid_line, TRACK_LINE_ALPHA_DEFAULT);
}

void Track_Start(void)
{
    g_track.state = TRACK_RUN;
    g_track.last_error = 0;
    PID_Reset(&g_track.pid_line);
}

void Track_Stop(void)
{
    g_track.state = TRACK_IDLE;
    Motor_Stop();
}

void Track_SetBaseSpeed(int32_t base_pwm)
{
    g_track.base_pwm = clamp_i32(base_pwm, 0, PWM_MAX_DUTY);
}

void Track_Process(uint8_t trace_status)
{
    uint8_t black_count = 0;
    int16_t error = trace_calc_error(trace_status, &black_count);
    int32_t turn;
    int32_t pwm_a;
    int32_t pwm_b;

    if (g_track.state == TRACK_IDLE)
    {
        Motor_Stop();
        return;
    }

    if (error == -32768)
    {
        g_track.state = TRACK_LOST;
    }
    else
    {
        g_track.state = TRACK_RUN;
    }

    if (g_track.state == TRACK_RUN)
    {
        g_track.last_error = error;
        turn = (int32_t)PID_Calc(&g_track.pid_line, 0.0f, (float)error);

        pwm_a = g_track.base_pwm + turn;
        pwm_b = g_track.base_pwm - turn;

        MotorA_SetSpeed(clamp_i32(pwm_a, 0, PWM_MAX_DUTY));
        MotorB_SetSpeed(clamp_i32(pwm_b, 0, PWM_MAX_DUTY));
        return;
    }

    if (g_track.last_error >= 0)
    {
        turn = -g_track.search_pwm;
    }
    else
    {
        turn = g_track.search_pwm;
    }

    pwm_a = g_track.search_pwm + turn;
    pwm_b = g_track.search_pwm - turn;

    MotorA_SetSpeed(clamp_i32(pwm_a, 0, PWM_MAX_DUTY));
    MotorB_SetSpeed(clamp_i32(pwm_b, 0, PWM_MAX_DUTY));
}
