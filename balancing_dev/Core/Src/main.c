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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "LTC6811.h"   /* LTC681x API + cell_asic, MD_ / CELL_CH_ enums, wakeup_* */
#include "LT_SPI.h"    /* LTC6811_Initialize + PB12 chip-select defines */
#include "bms_defs.h"  /* TOTAL_IC / ONE_IC / BROADCAST_ALL_SLAVES / bms_ic[] */
#include "measuring.h" /* measureAllVoltages() + voltages[][] / g_packVoltage */
#include "balancing.h" /* Balance_Apply() + BALANCING_ENABLED switch */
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
SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

cell_asic bms_ic[TOTAL_IC]; /* single Slave_V1.1 module register image (bms_defs.h) */

/* ---- link-probe results (Live Expressions; no UART printing) ----
 * g_probePecOkMask bit N = RDCFG at unicast address N answered with valid PEC
 * (bit 17 = broadcast). Expect exactly one bit set = the module's strap
 * address. 0 = dead link (wiring/LTC6820). g_probeRx[N][] = raw echo bytes.
 * g_slaveAddr = address the acquisition actually uses (probe overwrites the
 * default when it finds a responding address). */
volatile uint32_t g_probePecOkMask = 0;
volatile uint8_t  g_probeRx[18][8];
volatile uint8_t  g_slaveAddr = SLAVE_ADDR_DEFAULT;

bool REFON = true; //!< Reference Powered Up Bit (true means Vref remains powered on between conversions)
bool ADCOPT = false; //!< ADC Mode option bit (false selects the first set of ADC frequencies; matches balancing.c's set_cfgr)
bool gpioBits_a[5] = { true, true, true, true, true }; //!< GPIO pull-downs OFF so GPIO4/5=I2C SDA/SCL and GPIO3=NTC input are not clamped low
bool dccBits_a[12] = { false, false, false, false, false, false, false, false, false, false, false, false }; //!< Discharge cell switches, all off at boot

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void LTC6811_init(void);
static void ltc_link_probe(void);
static void MX_TIM4_Init(void);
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
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  LTC6811_init();
  ltc_link_probe(); /* one-shot RDCFG address sweep on the VCP — see comment above */
  MX_TIM4_Init(); /* start the 5 Hz acquisition interrupt (voltage 5 Hz, temp 1 Hz) */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* Acquisition + balancing run entirely in the TIM4 ISR (BMS_MeasureTick).
     * All observability is via Live Expressions: voltages[][], g_packVoltage,
     * temperaturesC[][], g_bal*, g_probe*, g_slaveAddr. No UART output. */
    __WFI();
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */
  /* The CubeMX prescaler (DIV2 -> 21 MHz) is far too fast for the
   * LTC6820/LTC6811 link; drop to 42 MHz / 64 ≈ 656 kHz (the proven master
   * ran the link at ~1 MHz). Re-init to apply. */
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END SPI2_Init 2 */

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
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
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
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* PB12 = LTC6820 chip select (software CS, see LT_SPI.h). Idle HIGH
   * (deasserted) — set the level before switching the pin to output so the
   * line never glitches low. */
  HAL_GPIO_WritePin(LTC6811_CHIP_SELECT_GPIO_PORT, LTC6811_CHIP_SELECT_GPIO_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = LTC6811_CHIP_SELECT_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LTC6811_CHIP_SELECT_GPIO_PORT, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Bare-metal TIM4 setup (the HAL TIM module is not compiled into this bench
 * build). TIM4 is on APB1: SYSCLK 84 MHz, APB1 prescaler /2 -> the APB1 timer
 * clock doubles back to 84 MHz. 84 MHz / 8400 / 2000 = 5 Hz update rate.
 *
 * The acquisition ISR is long (the 1 Hz temperature pass is ~50 ms). Its
 * internal isoSPI delays are DWT busy-waits (SysTick-independent), but the HAL
 * SPI transfers still use tick-based timeouts, so we raise SysTick above TIM4
 * to keep HAL_GetTick() advancing even while the ISR runs. */
static void MX_TIM4_Init(void)
{
  /* SysTick highest, TIM4 below it, so the HAL tick can preempt the long
   * acquisition ISR (keeps the SPI transfer timeouts working). Must be set
   * after SystemClock_Config, which re-inits the tick to its default priority. */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  __HAL_RCC_TIM4_CLK_ENABLE();
  TIM4->CR1  = 0;
  TIM4->PSC  = 8400U - 1U;       /* 84 MHz / 8400 = 10 kHz counter tick */
  TIM4->ARR  = 2000U - 1U;       /* 10 kHz / 2000 = 5 Hz update         */
  TIM4->CNT  = 0;
  TIM4->EGR  = TIM_EGR_UG;       /* force-load PSC/ARR                   */
  TIM4->SR  &= ~TIM_SR_UIF;      /* clear the update flag UG just set    */
  TIM4->DIER |= TIM_DIER_UIE;    /* enable update interrupt              */
  HAL_NVIC_SetPriority(TIM4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(TIM4_IRQn);
  TIM4->CR1 |= TIM_CR1_CEN;      /* start counting                       */
}

/* Called from TIM4_IRQHandler (stm32f4xx_it.c) at 5 Hz. Cell voltages and the
 * balancing DCC heartbeat run every tick; temperatures every 5th tick (1 Hz).
 * All isoSPI waits here are DWT busy-waits, so running in ISR context is safe
 * (see LTC681x.c ltc681x_quiet_conversion_delay). */
void BMS_MeasureTick(void)
{
  static uint8_t temp_divider = 0;

  measureAllVoltages(); /* 5 Hz */
  Balance_Apply();      /* 5 Hz — also the LTC6811 config-watchdog heartbeat */

  if (++temp_divider >= 5U)
  {
    temp_divider = 0;
    measureAllTemperatures(); /* 1 Hz */
  }

  HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin); /* 2.5 Hz liveness blink */
}

/* One-shot boot diagnostic: read the config register back (RDCFG) at every
 * unicast address 0..15 and at broadcast (17). LTC6811_init has just
 * broadcast-written the config, so a live link echoes it back with valid PEC.
 * Results go to the g_probe* globals (Live Expressions) — no UART. The first
 * unicast address that answers becomes g_slaveAddr, which the acquisition
 * uses for all reads (LTC6811-2 ignores broadcast READ commands). */
static void ltc_link_probe(void)
{
  for (uint8_t id = 0; id <= 17; id++)
  {
    if (id == 16) continue; /* 16 is not a valid address (0..15, 17=broadcast) */
    wakeup_sleep(ONE_IC);
    wakeup_idle(ONE_IC);
    LTC6811_rdcfg(ONE_IC, bms_ic, id);
    for (uint8_t b = 0; b < 8u; b++)
      g_probeRx[id][b] = bms_ic[0].config.rx_data[b];
    if (bms_ic[0].config.rx_pec_match == 0)
    {
      g_probePecOkMask |= (1uL << id);
      if (id < 16u && (g_probePecOkMask & 0xFFFFu) == (1uL << id))
        g_slaveAddr = id; /* first responding unicast address wins */
    }
  }
}

/* Same bring-up sequence as the proven master's LTC6811_init (docs/main.c). */
static void LTC6811_init(void)
{
  LTC6811_Initialize(); // Prepares the SPI dummy-TX buffer (SPI2 itself is CubeMX-initialized)
  LTC6811_init_cfg(ONE_IC, bms_ic); // Initializes the configuration registers to all 0s
  for (uint8_t current_ic = 0; current_ic < ONE_IC; current_ic++)
  {
    LTC6811_set_cfgr(current_ic, bms_ic, REFON, ADCOPT, gpioBits_a, dccBits_a);
  }
  LTC6811_reset_crc_count(ONE_IC, bms_ic); // sets the CRC count to 0
  LTC6811_init_reg_limits(ONE_IC, bms_ic); // register limits for LTC6811 (generic LTC681x lib also covers 6813 etc.)
  wakeup_sleep(ONE_IC);
  LTC6811_wrcfg(ONE_IC, bms_ic, BROADCAST_ALL_SLAVES); // push the config registers via SPI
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
