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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "OLED.h"
#include "trace.h"
#include "motor.h"
#include "key.h"
#include "track.h"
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
    MX_TIM2_Init();
    /* USER CODE BEGIN 2 */
    OLED_Init();
    OLED_Clear();
    OLED_ShowString(0, 0, "24H 8Line Track", OLED_6X8, 0);

    Trace_Init();
    Motor_Init();
    Key_Init();
    Track_Init();
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */

    uint32_t tick_last_oled = 0;
    uint8_t trace_status;
    uint8_t key_short, key_long;
    char disp_buf[22];
    uint8_t speed_index = 0;
    const int32_t speed_table[] = {1000, 1200, 1500};

    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        Key_Tick();
        key_short = Key_GetShortPress();
        key_long = Key_GetLongPress();

        /* KEY1 短按 → 启动/停止循迹      */
        if (key_short == KEY_ID_1)
        {
            if (g_track.state == TRACK_IDLE)
                Track_Start();
            else
                Track_Stop();
        }
        /* KEY2 短按 → 切换基准速度 */
        if (key_short == KEY_ID_2)
        {
            speed_index = (speed_index + 1) % (sizeof(speed_table) / sizeof(speed_table[0]));
            Track_SetBaseSpeed(speed_table[speed_index]);
        }
        /* 长按 → 紧急停机 */
        if (key_long)
            Track_Stop();

        trace_status = Trace_ReadAll();
        Track_Process(trace_status);

        if (HAL_GetTick() - tick_last_oled >= 200)
        {
            tick_last_oled = HAL_GetTick();
            snprintf(disp_buf, sizeof(disp_buf),
                     "TR%02X %s",
                     trace_status,
                     g_track.state == TRACK_IDLE ? "IDLE" : g_track.state == TRACK_RUN ? "RUN "
                                                                                       : "LOST");
            OLED_ShowString(0, 0, disp_buf, OLED_6X8, 0);

            snprintf(disp_buf, sizeof(disp_buf),
                     "BASE%04ld SP%04d",
                     (long)g_track.base_pwm,
                     (int)speed_table[speed_index]);
            OLED_ShowString(0, 1, disp_buf, OLED_6X8, 0);

            snprintf(disp_buf, sizeof(disp_buf),
                     "ERR%+05d %c",
                     (int)g_track.last_error,
                     (g_track.last_error >= 0) ? 'R' : 'L');
            OLED_ShowString(0, 2, disp_buf, OLED_6X8, 0);

            snprintf(disp_buf, sizeof(disp_buf),
                     "S%03d T%04d",
                     (int)g_track.search_pwm,
                     (int)g_track.turn_limit);
            OLED_ShowString(0, 3, disp_buf, OLED_6X8, 0);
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
