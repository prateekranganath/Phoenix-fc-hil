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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "../../../shared/boot_record.h"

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

/* Called from reset, before HAL enables SysTick or configures peripherals. */
static void try_start_application(void)
{
  const uint32_t app_base = 0x08008000U;
  const uint32_t *vectors = (const uint32_t *)app_base;
  const uint32_t initial_sp = vectors[0];
  const uint32_t reset_vector = vectors[1];

  /* A descending stack may start one byte past the last SRAM address. */
  if (initial_sp <= 0x20000400U || initial_sp > 0x20020000U ||
      (initial_sp & 7U) != 0U || (reset_vector & 1U) == 0U ||
      reset_vector < app_base || reset_vector > FLASH_END)
  {
    return;  /* Stay in the bootloader until the next reset. */
  }

  /* Publish the reset decision before entering normal application startup. */
  const uint32_t flags = RCC->CSR;
  int candidate = -1;
  if ((flags & RCC_CSR_SFTRSTF) && !(flags & (RCC_CSR_BORRSTF | RCC_CSR_PORRSTF)))
  {
    Checkpoint saved;
    candidate = Checkpoint_Select((const volatile RetainedState *)0x20000000U, &saved);
  }
  BOOT_DECISION->magic = 0;
  BOOT_DECISION->flags = flags;
  BOOT_DECISION->slot = candidate;
  __DMB();
  BOOT_DECISION->magic = BOOT_RECORD_MAGIC;
  __DSB();
  __disable_irq();
  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;
  const uint32_t last_bank = SCnSCB->ICTR & SCnSCB_ICTR_INTLINESNUM_Msk;
  for (uint32_t bank = 0U; bank <= last_bank; ++bank)
  {
    NVIC->ICER[bank] = UINT32_MAX;
    NVIC->ICPR[bank] = UINT32_MAX;
  }
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
  SCB->VTOR = app_base;
  __DSB();
  __ISB();

  /* Keep the stack switch and branch together; C must never use the new MSP. */
  __asm volatile ("msr msp, %0\n"
                  "cpsie i\n"
                  "bx %1" :: "r" (initial_sp), "r" (reset_vector) : "memory");
  __builtin_unreachable();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  try_start_application();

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
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  /* Publish the reset decision before entering normal application startup. */
  const uint32_t flags = RCC->CSR;
  int candidate = -1;
  if ((flags & RCC_CSR_SFTRSTF) && !(flags & (RCC_CSR_BORRSTF | RCC_CSR_PORRSTF)))
  {
    Checkpoint saved;
    candidate = Checkpoint_Select((const volatile RetainedState *)0x20000000U, &saved);
  }
  BOOT_DECISION->magic = 0;
  BOOT_DECISION->flags = flags;
  BOOT_DECISION->slot = candidate;
  __DMB();
  BOOT_DECISION->magic = BOOT_RECORD_MAGIC;
  __DSB();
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
