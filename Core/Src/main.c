/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   初始化底盘外设，启动定时器中断并运行主循环。
  * @author YLING
  * @date 2026/12/19
  *
  * TIM6、TIM7、TIM3 分别提供 1 ms、100 ms、1 s 周期中断。
  * TIM3 每秒翻转一次运行指示灯。主循环每 50 ms 检查 TIM6 计数，仅在计数更新时喂狗。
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
#include "fdcan.h"
#include "hrtim.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "alg_timer.h"
#include "app_chassis.h"
#include "app_data_exchange.h"
#include "app_IMU.h"
#include "app_motor.h"
#include "app_remote_control.h"
#include "dvc_power_meter.h"
#include "drv_wdg.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define IWDG_CHECK_INTERVAL_MS    50U
#define CHASSIS_CTRL_PERIOD_MS    1U   /* 与 CHASSIS_FOLLOW_DT = 0.001f 严格对齐 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static Struct_Timer tim6_run_timer;
static volatile uint32_t tim6_heartbeat;  /* TIM6 中断写入，主循环只读计数快照 */

static Struct_Power_Meter_Data   pm_data = {0};
static Struct_Power_Meter_Status pm_status = {0};
static bool pm_online = false;
 
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&LF_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&LB_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&RB_M3508);
    DJI_M3508_TIM_PID_PeriodElapsedCallback(&RF_M3508);

    FDCAN_TIM_PeriodElapsedCallback();

    /* 在 1 ms 周期任务结束时更新运行计数。 */
    Timer_TIM_1ms_Calculate_PeriodElapsedCallback(&tim6_run_timer);
    tim6_heartbeat = Get_Timer_Tick(&tim6_run_timer);
  }
  else if (htim->Instance == TIM7)
  {
    // 100ms 周期任务
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&LF_M3508);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&LB_M3508);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&RB_M3508);
    DJI_M3508_TIM_Alive_PeriodElapsedCallback(&RF_M3508);

  }
  else if (htim->Instance == TIM3)
  {
    // 每秒翻转一次运行指示灯
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
  }
}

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
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_IWDG_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_HRTIM1_Init();
  MX_TIM7_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  App_Chassis_Init();
  IWDG_Independent_Feed();
  App_Chassis_Motor_Init();
  App_Data_Exchange_Init();

  Init_Timer(&tim6_run_timer, 0U);  /* 只累计中断次数，不设置延时触发 */
  uint32_t last_tim6_heartbeat = tim6_heartbeat;
  uint32_t last_iwdg_check_ms = HAL_GetTick();
  uint32_t last_ctrl_ms = HAL_GetTick();
  
  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK ||
      HAL_TIM_Base_Start_IT(&htim7) != HAL_OK ||
      HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    App_IMU_Data_Processing();
    const uint32_t now_ms = HAL_GetTick();
    if ((now_ms - last_ctrl_ms) >= CHASSIS_CTRL_PERIOD_MS)
    {
      last_ctrl_ms = now_ms;
      App_Remote_Control();
    }

    App_Data_Exchange_Send_Chassis();
    pm_online = Dvc_Power_Meter_Get_Snapshot(&chassis_power_meter, &pm_data, &pm_status);

    /* 使用独立于 TIM6 的 SysTick 计时，TIM6 停止时仍能按期检查 */
    if ((now_ms - last_iwdg_check_ms) >= IWDG_CHECK_INTERVAL_MS)
    {
      last_iwdg_check_ms = now_ms;
      FDCAN_Recover_BusOff(&hfdcan2);
      FDCAN_Recover_BusOff(&hfdcan3);
      const uint32_t current_tim6_heartbeat = tim6_heartbeat;
      if (current_tim6_heartbeat != last_tim6_heartbeat)
      {
        last_tim6_heartbeat = current_tim6_heartbeat;
        IWDG_Independent_Feed();
      }
    }

    // DJI_M3508_Set_Target_Omega(&LF_M3508, 2.0f);
    // DJI_M3508_Set_Target_Omega(&LB_M3508, 2.0f);
    // DJI_M3508_Set_Target_Omega(&RB_M3508, 2.0f);
    // DJI_M3508_Set_Target_Omega(&RF_M3508, 2.0f);
    // HAL_Delay(5000);
    //
    // DJI_M3508_Set_Target_Omega(&LF_M3508, 5.0f);
    // DJI_M3508_Set_Target_Omega(&LB_M3508, 15.0f);
    // DJI_M3508_Set_Target_Omega(&RB_M3508, 15.0f);
    // DJI_M3508_Set_Target_Omega(&RF_M3508, 15.0f);
    // HAL_Delay(5000);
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 36;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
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
