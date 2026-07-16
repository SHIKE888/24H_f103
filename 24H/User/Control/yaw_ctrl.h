/**
 * @file    yaw_ctrl.h
 * @brief   Yaw 角度闭环 PID 控制 (基于 ICM42688 + Mahony)
 * @note    在速度环之上叠加角度修正, 实现直走/定角功能
 */

#ifndef CONTROL_YAW_CTRL_H_
#define CONTROL_YAW_CTRL_H_

#include "main.h"
#include "pid.h"

/* 运行模式 */
typedef enum
{
    MODE_IDLE = 0,    /* 停机 */
    MODE_TRACK = 1,   /* 循迹模式 */
    MODE_ANGLE = 2,   /* 角度闭环直走模式 */
    MODE_PENDING = 3, /* 角度模式等待中 (设定目标后延迟0.5s) */
    MODE_HYBRID = 4,  /* 融合模式 (180°往返) */
    MODE_FIG8 = 5,    /* 八字模式 (对角线交叉) */
} RunMode;

/* Yaw 角度控制器 */
typedef struct
{
    PID_t pid_yaw;             /* 角度 PID (独立参数) */
    float target_yaw;          /* 目标 Yaw 角 (度) */
    float saved_yaw;           /* 融合模式: 检测到黑线后预存的 Yaw+180 */
    float turn_output;         /* 角度 PID 输出的差速修正量 */
    int32_t base_speed;        /* 基准编码器速度 */
    RunMode mode;              /* 当前运行模式 */
    uint8_t motors_on;         /* 电机是否运行中 */
    uint32_t delay_tick;       /* 延迟启动时间戳 */
    uint8_t hybrid_phase;      /* 0=角度阶段, 1=循迹阶段 */
    uint8_t pending_phase;     /* 延迟后应进入的阶段 (0=角度, 1=循迹) */
    uint8_t auto_restart;      /* 是否允许自动重启动 (0=需按键, 1=自动)*/
    uint8_t coast_flag;        /* 是否处于丢线直冲状态 */
    uint32_t coast_tick;       /* 直冲开始时间戳 */
    uint16_t hybrid_entry_cnt; /* 进入循迹后缓加速计数, 0=已完成 */
    int8_t fig8_sign;          /* 八字模式: 对角线交替符号 (+1/-1) */
    uint32_t probe_tick;       /* 寻线时刻时间戳 (0=不在探测窗口) */
    uint8_t last_trace;        /* 最后一次有信号时的循迹通道值 */
    float fig8_ref_yaw;        /* 八字模式: 第1圈寻线时的Yaw作为基准 */
    uint8_t fig8_lap_count;    /* 八字模式: 已完成圈数 (用于判断是否需要校准) */
} YawCtrl;

/* 融合模式进入循迹缓加速参数 */
#define HYBRID_ENTRY_CYCLES 50       /* 缓加速周期数 (50×10ms=500ms) */
#define HYBRID_ENTRY_SPEED_MIN 0.35f /* 起始速度比例 (35%基准速度) */

/* 八字模式: 双U对角线的交叉角 2*atan2(80,100) ≈ 77.4° */
#define FIG8_CROSS_ANGLE 77.4f
/* 融合模式循迹自动找线窗口时间 */
#define PROBE_TIMEOUT_MS 5000 /* 寻线后5s内允许自动找线, 不计丢线 */

extern YawCtrl g_yaw;

void YawCtrl_Init(void);
void YawCtrl_SetTarget(float yaw_deg);
void YawCtrl_SetBaseSpeed(int32_t speed);
void YawCtrl_Start(void);
void YawCtrl_Stop(void);
void YawCtrl_Update(void); /* 在 100Hz 中调用 */

#endif /* CONTROL_YAW_CTRL_H_ */
