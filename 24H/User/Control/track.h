/**
 * @file    track.h
 * @brief   8路循迹小车控制接口
 */

#ifndef CONTROL_TRACK_H_
#define CONTROL_TRACK_H_

#include "main.h"
#include "pid.h"

/* 循迹转弯差速上限 */
#define TRACK_TURN_LIMIT 800

typedef enum
{
    TRACK_IDLE = 0,
    TRACK_RUN = 1,
    TRACK_LOST = 2,
} TrackState;

typedef struct
{
    TrackState state;
    PID_t pid_line;
    int32_t base_speed; /**< 目标编码器速度 (非PWM), 通过速度闭环实现 */
    int32_t search_pwm; /**< 丢线搜索PWM (备用) */
    int32_t turn_limit;
    int16_t last_error;
    uint8_t no_stop_on_lost; /**< 丢线时不 Motor_Stop (探测窗口用) */
} TrackCtrl;

extern TrackCtrl g_track;

void Track_Init(void);
void Track_Start(void);
void Track_Stop(void);
void Track_SetBaseSpeed(int32_t base_pwm);
void Track_Process(uint8_t trace_status);

extern TrackCtrl g_track;

#endif
