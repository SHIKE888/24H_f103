/**
 * @file    yaw_ctrl.c
 * @brief   Yaw 角度闭环 PID 控制实现
 * @note    角度闭环在 TIM1 中断 (100Hz) 中叠加到速度目标上
 */

#include "yaw_ctrl.h"
#include "motor.h"
#include "MahonyAHRS.h"
#include "trace.h"
#include "track.h"

#define YAW_KP_DEFAULT 10.0f
#define YAW_KI_DEFAULT 0.00f
#define YAW_KD_DEFAULT 0.0f
#define YAW_OUT_MAX 1500.0f /* 角度 PID 输出上限 (差速量) */
#define YAW_BASE_SPEED 500  /* 默认基准速度 */
#define START_DELAY_MS 800  /* 设定目标后延迟启动时间 (ms) */
#define COAST_MS 400        /* 丢线后直冲前进时间 (ms) */

YawCtrl g_yaw;

void YawCtrl_Init(void)
{
    g_yaw.mode = MODE_IDLE;
    g_yaw.motors_on = 0;
    g_yaw.target_yaw = 0.0f;
    g_yaw.saved_yaw = 0.0f;
    g_yaw.turn_output = 0.0f;
    g_yaw.base_speed = YAW_BASE_SPEED;
    g_yaw.delay_tick = 0;
    g_yaw.hybrid_phase = 0;
    g_yaw.pending_phase = 0;
    g_yaw.auto_restart = 0;
    g_yaw.coast_flag = 0;
    g_yaw.coast_tick = 0;
    g_yaw.hybrid_entry_cnt = 0;
    g_yaw.fig8_sign = 0;
    g_yaw.probe_tick = 0;
    g_yaw.last_trace = 0;
    g_yaw.fig8_ref_yaw = 0.0f;
    g_yaw.fig8_lap_count = 0;
    PID_Init(&g_yaw.pid_yaw, YAW_KP_DEFAULT, YAW_KI_DEFAULT,
             YAW_KD_DEFAULT, YAW_OUT_MAX);
    PID_SetAlpha(&g_yaw.pid_yaw, 0.2f);
}

void YawCtrl_SetTarget(float yaw_deg)
{
    g_yaw.target_yaw = yaw_deg;
    g_yaw.auto_restart = 1; /* 用户操作: 授权后续自动重启 */
    PID_Reset(&g_yaw.pid_yaw);
    g_yaw.delay_tick = HAL_GetTick();
    if (g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8)
        g_yaw.pending_phase = 0;
    else
        g_yaw.mode = MODE_PENDING;
}

void YawCtrl_SetBaseSpeed(int32_t speed)
{
    g_yaw.base_speed = speed;
}

void YawCtrl_Start(void)
{
    g_yaw.mode = MODE_ANGLE;
    g_yaw.motors_on = 1;
    g_yaw.target_yaw = yaw_mahony;
    PID_Reset(&g_yaw.pid_yaw);
    Motor_SetTargetSpeed_Reset(g_yaw.base_speed, g_yaw.base_speed);
}

/**
 * @brief 急停: 停止电机但保持当前模式和目标方向
 */
void YawCtrl_Stop(void)
{
    g_yaw.motors_on = 0;
    Motor_Stop();
}

/**
 * @brief 角度闭环更新 (100Hz, TIM1 中断中调用)
 * @note  计算 Yaw 偏差 → PID 输出差速量 → 叠加到电机目标速度
 */
void YawCtrl_Update(void)
{
    /* 全局: 非搜索状态下持续更新 last_trace */
    {
        uint8_t trace_raw = Trace_ReadAll();
        if (trace_raw != 0x00)
        {
            /* 搜索自转期间不更新, 防止地板杂讯污染方向 */
            if (!(g_yaw.probe_tick != 0 &&
                  HAL_GetTick() - g_yaw.probe_tick < PROBE_TIMEOUT_MS &&
                  g_yaw.mode == MODE_HYBRID && g_yaw.hybrid_phase == 1))
            {
                g_yaw.last_trace = trace_raw;
            }
        }
    }

    /* MODE_PENDING 或 HYBRID/FIG8 待启动: 等待延迟满后自动启动 */
    /* 仅当 auto_restart==1 (用户按下过按键) 时才允许自动启动 */
    if (g_yaw.mode == MODE_PENDING ||
        ((g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8) && g_yaw.auto_restart && !g_yaw.motors_on))
    {
        if (HAL_GetTick() - g_yaw.delay_tick >= START_DELAY_MS)
        {
            g_yaw.motors_on = 1;
            if (g_yaw.mode == MODE_PENDING)
                g_yaw.mode = MODE_ANGLE;
            /* HYBRID/FIG8 模式保持原 mode */
            g_yaw.hybrid_phase = g_yaw.pending_phase;
            PID_Reset(&g_yaw.pid_yaw);
            Motor_SetTargetSpeed_Reset(g_yaw.base_speed, g_yaw.base_speed);
        }
        return;
    }

    /* ==================== 融合模式 / 八字模式 ==================== */
    if (g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8)
    {
        if (!g_yaw.motors_on)
        {
            /* auto_restart==0 (如刚切换模式): 保持静止, 等按键启动 */
            return;
        }

        if (g_yaw.hybrid_phase == 0)
        {
            /* ---- 角度阶段: Yaw闭环直走, 寻黑线 ---- */
            float err = g_yaw.target_yaw - yaw_mahony;
            while (err > 180.0f)
                err -= 360.0f;
            while (err < -180.0f)
                err += 360.0f;
            g_yaw.turn_output = PID_Calc(&g_yaw.pid_yaw, 0.0f, err);

            int32_t spd_a = g_yaw.base_speed + (int32_t)g_yaw.turn_output;
            int32_t spd_b = g_yaw.base_speed - (int32_t)g_yaw.turn_output;
            if (spd_a > PWM_MAX_DUTY)
                spd_a = PWM_MAX_DUTY;
            if (spd_a < -PWM_MAX_DUTY)
                spd_a = -PWM_MAX_DUTY;
            if (spd_b > PWM_MAX_DUTY)
                spd_b = PWM_MAX_DUTY;
            if (spd_b < -PWM_MAX_DUTY)
                spd_b = -PWM_MAX_DUTY;
            Motor_SetTargetSpeed(spd_a, spd_b);

            /* 检测到黑线 → 停车, 预存角度, 延迟后切循迹 */
            if (Trace_ReadAll() != 0x00)
            {
                Motor_Stop();
                g_yaw.motors_on = 0;

                if (g_yaw.mode == MODE_FIG8)
                {
                    if (g_yaw.fig8_lap_count == 0)
                        g_yaw.fig8_ref_yaw = yaw_mahony;

                    float offset = (float)g_yaw.fig8_sign * FIG8_CROSS_ANGLE;
                    float correction = 0.0f;

                    if (g_yaw.fig8_lap_count >= 2)
                    {
                        /* 校准: 偏差量每轮单独算, 不累积 */
                        correction = yaw_mahony - g_yaw.fig8_ref_yaw;
                        while (correction > 180.0f)
                            correction -= 360.0f;
                        while (correction < -180.0f)
                            correction += 360.0f;
                        /* sign=+1 时 err=+δ → 要减δ(偏右), sign=-1 时 err=-δ → 要加δ */
                        correction = -correction;
                    }

                    g_yaw.saved_yaw = yaw_mahony + 180.0f + offset + correction;
                    g_yaw.fig8_sign = -g_yaw.fig8_sign;
                    g_yaw.fig8_lap_count++;
                }
                else
                {
                    /* 融合模式: 标准反向 180° */
                    g_yaw.saved_yaw = yaw_mahony + 180.0f;
                }

                while (g_yaw.saved_yaw > 180.0f)
                    g_yaw.saved_yaw -= 360.0f;
                while (g_yaw.saved_yaw < -180.0f)
                    g_yaw.saved_yaw += 360.0f;
                g_yaw.delay_tick = HAL_GetTick();
                g_yaw.pending_phase = 1;                      /* 延迟后 → 循迹阶段 */
                g_yaw.hybrid_entry_cnt = HYBRID_ENTRY_CYCLES; /* 启动缓加速 */
                g_yaw.probe_tick = HAL_GetTick();             /* 开始探测窗口 */
                g_yaw.last_trace = Trace_ReadAll();           /* ← 初始保存此时传感器值 */
            }
        }
        else /* hybrid_phase == 1 */
        {
            /* ---- 循迹阶段 ---- */
            /* main.c 中 Track_Process 每周期更新状态, 这里只做电机控制 */

            uint8_t trace_now = Trace_ReadAll();

            /* 有信号: 更新 last_trace, 电机由 Track_Process 负责 */
            if (trace_now != 0x00)
            {
                g_yaw.last_trace = trace_now;
                g_yaw.coast_flag = 0;
                return;
            }

            /* ─── 丢线 ─── */

            /* 探测窗口内: 一直搜索到找到线为止, 不限时 */
            if (g_yaw.probe_tick != 0 &&
                HAL_GetTick() - g_yaw.probe_tick < PROBE_TIMEOUT_MS)
            {
                int32_t slow = (int32_t)((float)g_yaw.base_speed * 0.25f);
                if (g_yaw.last_trace & 0xF0)
                    Motor_SetTargetSpeed(slow, -slow); /* 线在左: 右转去找 */
                else
                    Motor_SetTargetSpeed(-slow, slow); /* 线在右: 左转去找 */
                return;
            }

            /* 窗口外: coast 直冲 → 切角度 */
            if (!g_yaw.coast_flag)
            {
                g_yaw.coast_flag = 1;
                g_yaw.coast_tick = HAL_GetTick();
            }
            /* coast 进行中: 持续输出等速 */
            if (HAL_GetTick() - g_yaw.coast_tick < COAST_MS)
            {
                Motor_SetTargetSpeed(g_yaw.base_speed, g_yaw.base_speed);
            }
            else
            {
                /* coast 完成 → 停车 → 切角度阶段 */
                Motor_Stop();
                g_yaw.motors_on = 0;
                g_yaw.target_yaw = g_yaw.saved_yaw;
                g_yaw.auto_restart = 1;
                PID_Reset(&g_yaw.pid_yaw);
                g_yaw.delay_tick = HAL_GetTick();
                g_yaw.pending_phase = 0;
                g_yaw.coast_flag = 0;
            }
        }
        return;
    }

    /* ==================== 纯角度模式 ==================== */
    if (g_yaw.mode != MODE_ANGLE)
        return;
    if (!g_yaw.motors_on)
        return;

    float err = g_yaw.target_yaw - yaw_mahony;
    while (err > 180.0f)
        err -= 360.0f;
    while (err < -180.0f)
        err += 360.0f;

    g_yaw.turn_output = PID_Calc(&g_yaw.pid_yaw, 0.0f, err);

    int32_t spd_a = g_yaw.base_speed + (int32_t)g_yaw.turn_output;
    int32_t spd_b = g_yaw.base_speed - (int32_t)g_yaw.turn_output;

    if (spd_a > PWM_MAX_DUTY)
        spd_a = PWM_MAX_DUTY;
    if (spd_a < -PWM_MAX_DUTY)
        spd_a = -PWM_MAX_DUTY;
    if (spd_b > PWM_MAX_DUTY)
        spd_b = PWM_MAX_DUTY;
    if (spd_b < -PWM_MAX_DUTY)
        spd_b = -PWM_MAX_DUTY;

    Motor_SetTargetSpeed(spd_a, spd_b);
}
