/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "OLED.h"
#include "trace.h"
#include "motor.h"
#include "key.h"
#include "track.h"
#include "encoder.h"
#include "pid.h"
#include "usart.h"
#include "icm42688_driver.h"
#include "MahonyAHRS.h"
#include "yaw_ctrl.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C2_Init();
    MX_SPI1_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM2_Init();
    MX_TIM1_Init();
    MX_USART2_UART_Init();
    /* USER CODE BEGIN 2 */
    OLED_Init();
    OLED_Clear();
    OLED_ShowString(0, 0, "24H Init", 12, 0);

    Trace_Init();
    Motor_Init();
    Encoder_Init();
    Key_Init();
    Track_Init();

    /* 初始化速度闭环 PID (KP,KI 需根据实测整定) */
    PID_Init(&g_speed_pid_a, 3.0f, 0.5f, 0.2f, (float)PWM_MAX_DUTY);
    PID_Init(&g_speed_pid_b, 3.0f, 0.5f, 0.2f, (float)PWM_MAX_DUTY);
    PID_SetAlpha(&g_speed_pid_a, 0.3f);
    PID_SetAlpha(&g_speed_pid_b, 0.3f);
    Motor_SpeedControl_Init();

    /* ---- ICM42688 初始化 ---- */
    {
        GPIO_InitTypeDef cs = {0};
        cs.Pin = ICM_CS_Pin;
        cs.Mode = GPIO_MODE_OUTPUT_PP;
        cs.Pull = GPIO_NOPULL;
        cs.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(ICM_CS_GPIO_Port, &cs);
    }
    if (Init_ICM42688() != 0x47)
    {
        OLED_ShowString(0, 0, "ICM42688 FAIL!", 12, 0);
    }
    else
    {
        OLED_ShowString(0, 0, "ICM42688 OK    ", 12, 0);
        IMU_Calibrate();
        OLED_ShowString(0, 1, "Calib done     ", 12, 0);
    }
    Mahony_Init(100.0f); /* 100Hz 采样频率, 与 TIM1 匹配 */

    /* 初始化 Yaw 角度闭环 PID */
    YawCtrl_Init();

    /* 启动 TIM1 中断 (100Hz): 编码器+速度闭环+IMU姿态解算+角度闭环 */
    HAL_TIM_Base_Start_IT(&htim1);
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */

    uint32_t tick_last_oled = 0;
    uint32_t tick_last_track = 0;
    uint8_t trace_status = 0;
    uint8_t key_short, key_long;
    char disp_buf[32];
    uint8_t speed_index = 0;
    /* 速度表: 目标编码器速度值 (非PWM) */
    const int32_t speed_table[] = {500, 750, 1000};

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        Key_Tick();
        key_short = Key_GetShortPress();
        key_long = Key_GetLongPress();

        /* ============ 长按 KEY2 → 切换模式 (不启动) ============ */
        if (key_long == KEY_ID_2)
        {
            Track_Stop();
            Motor_Stop();
            g_yaw.motors_on = 0;
            g_yaw.auto_restart = 0; /* 切换模式: 禁止自动启动 */
            g_yaw.delay_tick = HAL_GetTick();

            if (g_yaw.mode == MODE_IDLE || g_yaw.mode == MODE_TRACK)
            {
                g_yaw.mode = MODE_ANGLE;
                g_yaw.target_yaw = yaw_mahony;
                PID_Reset(&g_yaw.pid_yaw);
            }
            else if (g_yaw.mode == MODE_ANGLE || g_yaw.mode == MODE_PENDING)
            {
                g_yaw.mode = MODE_HYBRID;
                g_yaw.hybrid_phase = 0;
                g_yaw.target_yaw = yaw_mahony;
                PID_Reset(&g_yaw.pid_yaw);
            }
            else if (g_yaw.mode == MODE_HYBRID)
            {
                g_yaw.mode = MODE_FIG8;
                g_yaw.hybrid_phase = 0;
                g_yaw.fig8_sign = 1;
                g_yaw.fig8_ref_yaw = 0.0f;
                g_yaw.fig8_lap_count = 0;
                g_yaw.target_yaw = yaw_mahony;
                PID_Reset(&g_yaw.pid_yaw);
            }
            else /* MODE_FIG8 */
            {
                /* → 循迹模式 */
                YawCtrl_Stop();
                g_yaw.mode = MODE_TRACK;
                g_track.state = TRACK_IDLE;
            }
        }

        /* ============ 短按 KEY1 → 启动 ============ */
        if (key_short == KEY_ID_1)
        {
            if (g_yaw.mode == MODE_ANGLE || g_yaw.mode == MODE_PENDING)
            {
                /* 角度模式: 设定目标Yaw → PENDING 0.5s后启动 */
                YawCtrl_SetTarget(yaw_mahony);
            }
            else if (g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8)
            {
                /* 融合/八字模式: 记录当前Yaw为目标 → 0.5s后启动角度阶段 */
                YawCtrl_SetTarget(yaw_mahony);
            }
            else
            {
                if (g_track.state == TRACK_IDLE)
                {
                    Track_Start();
                    Motor_SetTargetSpeed_Reset(g_track.base_speed, g_track.base_speed);
                }
                else
                {
                    Track_Stop();
                }
            }
        }

        /* ============ 短按 KEY2 → 切换速度档 ============ */
        if (key_short == KEY_ID_2)
        {
            speed_index = (speed_index + 1) % (sizeof(speed_table) / sizeof(speed_table[0]));
            Track_SetBaseSpeed(speed_table[speed_index]);
            YawCtrl_SetBaseSpeed(speed_table[speed_index]);
            if (g_track.state != TRACK_IDLE)
                Motor_SetTargetSpeed(g_track.base_speed, g_track.base_speed);
        }

        /* ============ 长按 KEY1 → 急停 (保持当前模式和目标) ============ */
        if (key_long == KEY_ID_1)
        {
            Track_Stop();
            YawCtrl_Stop();         /* 仅关电机, 不退出模式 */
            g_yaw.auto_restart = 0; /* 急停取消自动重启授权, 需重新按键 */
        }

        if (HAL_GetTick() - tick_last_track >= 10)
        {
            tick_last_track = HAL_GetTick();
            trace_status = Trace_ReadAll();

            /* 融合/八字模式循迹: Track 未启动时自动启动 */
            if ((g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8) && g_yaw.hybrid_phase == 1 && g_track.state != TRACK_LOST && g_track.state == TRACK_IDLE)
            {
                Track_Start();
                Motor_SetTargetSpeed(g_track.base_speed, g_track.base_speed);
            }
            if ((g_yaw.mode == MODE_HYBRID || g_yaw.mode == MODE_FIG8) && g_yaw.hybrid_phase == 1)
            {
                /* 缓加速斜坡 */
                if (g_yaw.hybrid_entry_cnt > 0)
                {
                    g_yaw.hybrid_entry_cnt--;
                    float ramp = 1.0f - (float)g_yaw.hybrid_entry_cnt / (float)HYBRID_ENTRY_CYCLES;
                    ramp = ramp * (1.0f - HYBRID_ENTRY_SPEED_MIN) + HYBRID_ENTRY_SPEED_MIN;
                    g_track.base_speed = (int32_t)((float)g_yaw.base_speed * ramp);
                    g_track.turn_limit = TRACK_TURN_LIMIT;
                }
                else
                {
                    g_track.base_speed = g_yaw.base_speed;
                }

                /* 窗口内丢线时不让 Track_Process Motor_Stop */
                g_track.no_stop_on_lost =
                    (g_yaw.probe_tick != 0 &&
                     HAL_GetTick() - g_yaw.probe_tick < PROBE_TIMEOUT_MS)
                        ? 1
                        : 0;

                Track_Process(trace_status);
            }
            else
            {
                Track_Process(trace_status);
            }

            /* 速度闭环已在 TIM1 中断 (100Hz) 中执行 */
        }

        if (HAL_GetTick() - tick_last_oled >= 50)
        {
            tick_last_oled = HAL_GetTick();

            /* 第0行: 模式 + 状态 */
            if (g_yaw.mode == MODE_ANGLE)
                snprintf(disp_buf, sizeof(disp_buf), "ANG T%+4.0f S%04d", g_yaw.target_yaw, (int)g_yaw.base_speed);
            else if (g_yaw.mode == MODE_PENDING)
                snprintf(disp_buf, sizeof(disp_buf), "PEN T%+4.0f S%04d", g_yaw.target_yaw, (int)g_yaw.base_speed);
            else if (g_yaw.mode == MODE_HYBRID)
                snprintf(disp_buf, sizeof(disp_buf), "HYB %s S%04d",
                         g_yaw.hybrid_phase ? "TRACK" : "ANGLE", (int)g_yaw.base_speed);
            else if (g_yaw.mode == MODE_FIG8)
                snprintf(disp_buf, sizeof(disp_buf), "F8 %s S%04d",
                         g_yaw.hybrid_phase ? "TRACK" : "ANGLE", (int)g_yaw.base_speed);
            else
                snprintf(disp_buf, sizeof(disp_buf),
                         "%d%d%d%d%d%d%d%d %s",
                         (trace_status >> 0) & 1, (trace_status >> 1) & 1,
                         (trace_status >> 2) & 1, (trace_status >> 3) & 1,
                         (trace_status >> 4) & 1, (trace_status >> 5) & 1,
                         (trace_status >> 6) & 1, (trace_status >> 7) & 1,
                         g_track.state == TRACK_IDLE  ? "IDL"
                         : g_track.state == TRACK_RUN ? "RUN"
                                                      : "LST");
            OLED_ShowString(0, 0, disp_buf, 12, 0);

            /* 第1行: 左电机A 编码器目标/实际/PWM (快照值, 与PID计算一致) */
            snprintf(disp_buf, sizeof(disp_buf),
                     "L:%+05d/%+06d/%05d",
                     (int)g_target_speed_a,
                     (int)g_speed_snapshot_a,
                     (int)g_pwm_actual_a);
            OLED_ShowString(0, 1, disp_buf, 12, 0);

            /* 第2行: 右电机B 编码器目标/实际/PWM (快照值, 与PID计算一致) */
            snprintf(disp_buf, sizeof(disp_buf),
                     "R:%+05d/%+06d/%05d",
                     (int)g_target_speed_b,
                     (int)g_speed_snapshot_b,
                     (int)g_pwm_actual_b);
            OLED_ShowString(0, 2, disp_buf, 12, 0);

            /* 第3行: 系统参数 + 误差 (快照值) */
            int32_t err_a = g_target_speed_a - g_speed_snapshot_a;
            int32_t err_b = g_target_speed_b - g_speed_snapshot_b;
            snprintf(disp_buf, sizeof(disp_buf),
                     "E%+05d/%+05d BS%04d",
                     (int)err_a, (int)err_b,
                     (int)g_track.base_speed);
            OLED_ShowString(0, 3, disp_buf, 12, 0);

            /* 第4行: 欧拉角 Roll/Pitch/Yaw */
            snprintf(disp_buf, sizeof(disp_buf),
                     "R%+4.0f P%+4.0f Y%+6.1f",
                     roll_mahony, pitch_mahony, yaw_mahony);
            OLED_ShowString(0, 4, disp_buf, 12, 0);

            /* ---- USART2 遥测 ---- */
            {
                static char tele_buf[128];
                int32_t err_a = g_target_speed_a - g_speed_snapshot_a;
                int32_t err_b = g_target_speed_b - g_speed_snapshot_b;
                float yaw_err = g_yaw.target_yaw - yaw_mahony;
                while (yaw_err > 180.0f)
                    yaw_err -= 360.0f;
                while (yaw_err < -180.0f)
                    yaw_err += 360.0f;

                int len = snprintf(tele_buf, sizeof(tele_buf),
                                   "debug:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f\n",
                                   (int)g_target_speed_a, (int)g_target_speed_b,
                                   (int)g_speed_snapshot_a, (int)g_speed_snapshot_b,
                                   (int)g_pwm_actual_a, (int)g_pwm_actual_b,
                                   (int)err_a, (int)err_b,
                                   (int)g_track.state, (int)g_track.base_speed,
                                   g_yaw.target_yaw, yaw_mahony);
                HAL_UART_Transmit(&huart2, (uint8_t *)tele_buf, len, 10);
            }
        }
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* ====================== TIM1 周期中断回调 (100Hz) ====================== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        Encoder_Update(10);          /* 编码器脉冲采集       */
        Motor_SpeedControl_Update(); /* 速度闭环 PID → PWM  */

        /* 100Hz IMU 姿态解算 */
        Get_Acc_ICM42688();
        Get_Gyro_ICM42688();

        MahonyAHRSupdateIMU(
            icm42688_gyro_x * 0.0174533f,
            icm42688_gyro_y * 0.0174533f,
            icm42688_gyro_z * 0.0174533f,
            icm42688_acc_x, icm42688_acc_y, icm42688_acc_z);
        Mahony_computeAngles();

        /* 角度闭环 (Yaw 控制) */
        YawCtrl_Update();
    }
}

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
