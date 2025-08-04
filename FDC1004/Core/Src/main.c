/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FDC1004.h"
#include "priming_mgr.h"
#include "delay.h"
#include "driver_init.h"
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Define which channels to use (STM32 mapping)
#define FDC1004_CHANNEL_2    1  // CIN2 (Pin 3) - Your channel 2
#define FDC1004_CHANNEL_4    3  // CIN4 (Pin 5) - Your channel 4
#define AVG_COUNT            10 // Number of samples for averaging
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;  // Updated to I2C2
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t retVal;
double detCapacitance_ch2 = 0;
double detCapacitance_ch4 = 0;
uint8_t debug_retval_ch2 = 0;
uint8_t debug_retval_ch4 = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART2_UART_Init(void);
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
  MX_I2C2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // Initialize FDC1004 sensor system
  FDC1004_Init();
  HAL_UART_Transmit(&huart2, (uint8_t*)"FDC1004 initialized successfully!\r\n", 36, 1000);


  HAL_Delay(1000);  // Wait for sensor stabilization

  // Initialize Channel 2 (CIN2) baseline
  retVal = FDC1004_MeasureCapacitance(FDC1004_CHANNEL_2, &detCapacitance_ch2);
  debug_retval_ch2 = retVal;
  if (retVal == HAL_OK)
  {
      float sum2 = 0;
      for (int i = 0; i < AVG_COUNT; i++)
      {
          if (FDC1004_MeasureCapacitance(FDC1004_CHANNEL_2, &detCapacitance_ch2) == HAL_OK)
          {
              sum2 += detCapacitance_ch2;
          }
          HAL_Delay(10);
      }
      detCapacitance_ch2 = sum2 / AVG_COUNT;
      SetInitialCapcitance(2, (detCapacitance_ch2 * 100));
      HAL_UART_Transmit(&huart2, (uint8_t*)"Channel 2 baseline set\r\n", 24, 1000);
  } else {
      HAL_UART_Transmit(&huart2, (uint8_t*)"ERROR: Channel 2 initialization failed!\r\n", 42, 1000);
  }

  // Initialize Channel 4 (CIN4) baseline
  retVal = FDC1004_MeasureCapacitance(FDC1004_CHANNEL_4, &detCapacitance_ch4);
  debug_retval_ch4 = retVal;
  if (retVal == HAL_OK)
  {
      float sum4 = 0;
      for (int i = 0; i < AVG_COUNT; i++)
      {
          if (FDC1004_MeasureCapacitance(FDC1004_CHANNEL_4, &detCapacitance_ch4) == HAL_OK)
          {
              sum4 += detCapacitance_ch4;
          }
          HAL_Delay(10);
      }
      detCapacitance_ch4 = sum4 / AVG_COUNT;
      SetInitialCapcitance(4, (detCapacitance_ch4 * 100));
      HAL_UART_Transmit(&huart2, (uint8_t*)"Channel 4 baseline set\r\n", 24, 1000);
  } else {
      HAL_UART_Transmit(&huart2, (uint8_t*)"ERROR: Channel 4 initialization failed!\r\n", 42, 1000);
  }

  HAL_UART_Transmit(&huart2, (uint8_t*)"=== FDC1004 Multi-Channel System Started ===\r\n", 48, 1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    float sum2 = 0;
    float sum4 = 0;

    // Measure Channel 2 (CIN2) with averaging
    for (int i = 0; i < AVG_COUNT; i++)
    {
        debug_retval_ch2 = FDC1004_MeasureCapacitance(FDC1004_CHANNEL_2, &detCapacitance_ch2);
        if (debug_retval_ch2 == HAL_OK)
        {
            sum2 += detCapacitance_ch2;
            HAL_Delay(10);
        }

        debug_retval_ch4 = FDC1004_MeasureCapacitance(FDC1004_CHANNEL_4, &detCapacitance_ch4);
        if (debug_retval_ch4 == HAL_OK)
        {
            sum4 += detCapacitance_ch4;
            HAL_Delay(10);
        }
    }

    // Calculate averaged values
    detCapacitance_ch2 = sum2 / AVG_COUNT;
    detCapacitance_ch4 = sum4 / AVG_COUNT;

    // Process priming logic for both channels
    ExecPrimingMgr(2, (detCapacitance_ch2 * 100));
    ExecPrimingMgr(4, (detCapacitance_ch4 * 100));

    // Optional: Print status every few cycles
    static uint32_t print_counter = 0;
    if (++print_counter >= 100) {  // Print every 100 cycles
        uint8_t liquid_status = GetLiquidStatus();
        
        // Send CH2 value
        HAL_UART_Transmit(&huart2, (uint8_t*)"CH2: ", 5, 1000);
        
        // Send CH4 value  
        HAL_UART_Transmit(&huart2, (uint8_t*)" | CH4: ", 8, 1000);
        
        // Send Status
        HAL_UART_Transmit(&huart2, (uint8_t*)" | Status: ", 11, 1000);
        if (liquid_status) {
            HAL_UART_Transmit(&huart2, (uint8_t*)"LIQUID DETECTED", 15, 1000);
        } else {
            HAL_UART_Transmit(&huart2, (uint8_t*)"NO LIQUID", 9, 1000);
        }
        HAL_UART_Transmit(&huart2, (uint8_t*)"\r\n", 2, 1000);
        
        print_counter = 0;
    }

    HAL_Delay(10);
    /* USER CODE END 3 */
  }
  /* USER CODE END WHILE */
}


/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{
  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */

  Driver_I2C2_Init();

  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */

  Driver_USART2_UART_Init();

  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* USER CODE END MX_GPIO_Init_1 */

  Driver_GPIO_Init();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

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

#ifdef  USE_FULL_ASSERT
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
