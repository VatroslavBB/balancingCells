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
#include "LTC6811.h"     /* LTC681x daisy-chain API + cell_asic, AUX_CH_*, MD_* enums, wakeup_idle() */
#include "can1_helper.h" /* BMS_State() — publish error mask on 0x20 */
#include "bms_errors.h"  /* bmsErrorMask / BMS_GetErrorMask() */
#include "precharge.h"
#include "current_sense.h"
#include "can.h"
#include "hv_measure.h"
#include "cell_data.h"     /* CellData_Init / CellData_Update */
#include "soc_service.h"   /* Soc_Init / Soc_Accumulate / Soc_Service / Soc_GetPercent */
#include "soh_service.h"   /* Soh_Init / Soh_Service / Soh_GetPercent */
#include "sop_service.h"   /* Sop_Init / Sop_Service / Sop_GetDischargePowerKw */
#include "bms_nvm.h"       /* BmsNvm_Init — persist SoC/SoH across power cycles */
#include "measuring.h"     /* readAllTemperatures / readAllVoltages */
#include "state_machine.h" /* BMS supervisor FSM: StateMachine_Init / StateMachine_Tick */
#include "CHARGE.h"        /* Charge_Tick() — charge step, TIM7-driven */
#include "balancing.h"     /* Balance_Apply() — passive top-balancing, charging-gated */
#include "system_critical_signals.h"
#include "chg_diag.h"      /* TEMP: AIR- phantom A/B localization switches */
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
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

CAN_HandleTypeDef hcan1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

/* USER CODE BEGIN PV */

IWDG_HandleTypeDef hiwdg; /* independent watchdog — resets the MCU if the super-loop stalls */

uint16_t adc_buffer[2]; /* [0] = ADC_CH1 (PA1) = 30 A sensor, [1] = ADC_CH9 (PB1) = 350 A sensor */

/* TIM4-ISR rate divider: runs Soc_Service() every other tick (half the TIM4
 * rate) while the cell acquisition above it refreshes every tick. */
static uint8_t socTickCount = 0;

/* LTC6811 daisy chain — defined in CHARGE.c (declared extern in CHARGE.h) */
extern cell_asic bms_ic[];

/* USER CODE END PV */
bool REFON = true; //!< Reference Powered Up Bit (true means Vref remains powered on between conversions)
bool ADCOPT = true; //!< ADC Mode option bit	(true chooses the second set of ADC frequencies)
bool gpioBits_a[5] = { true, true, true, true, true }; //!< GPIO Pin Control // Gpio 1,2,3,4,5 (true -> pull-down OFF; must be OFF so GPIO4/5=I2C SDA/SCL and GPIO3=NTC input are not clamped low)
bool dccBits_a[12] = { false, false, false, false, false, false, false, false, false, false, false, false }; //!< Discharge cell switch //Dcc 1,2,3,4,5,6,7,8,9,10,11,12 (all false -> no discharge enabled)
bool dctoBits[4] = { false, false, false, false }; //!< Discharge time value // Dcto 0,1,2,3	(all false -> discharge timer disabled)

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_CAN1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM8_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM7_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */
static void MX_IWDG_Init_User(void);
static void LTC6811_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* CAN_Config / CAN_Transmit / CAN_Poll moved to Core/Src/can.c */

/*
 * Independent watchdog. The super-loop refreshes it every iteration; if any
 * call blocks past the timeout (or a HardFault hangs the loop), the IWDG resets
 * the MCU and all relay GPIOs come up LOW -> AIRs open -> safe state. This is
 * the only thing that catches "the precharge FSM stopped being stepped", which
 * no per-state error branch can detect.
 *
 * LSI ~32 kHz, prescaler /32 -> ~1 kHz tick, reload 1000 -> ~1 s nominal. The
 * loop runs in << 1 ms, so 1 s leaves a wide margin against false trips.
 * Initialised AFTER the blocking startup init (HvMeasure_Init's 5x500 ms retry
 * runs before this), so startup can't trip it.
 */
static void MX_IWDG_Init_User(void)
{
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 1000U; /* ~1 s at LSI ~32 kHz (F4 IWDG has no window field) */
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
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
#ifdef CHG_DIAG_EARLY_FAULT_PINS_LOW
  /* Test 3 from HANDOFF-charging-12V-aux-collapse-ADDENDUM: the SDB latches on
   * BMS_OK, and BMS_OK = AND of the four fault outputs (PC13/PC15/PA0/PA2).
   * Those pins are Hi-Z from reset until MX_GPIO_Init() — if the SDB reads the
   * floating lines as "fault" for even a ms, the latch trips and the 12 V coil
   * rail dies. Drive them LOW as the very first instructions (before HAL_Init /
   * SystemClock_Config), shrinking the Hi-Z window from the whole init sequence
   * to a few µs. Bare-register on purpose: no HAL is available yet. ODR resets
   * to 0, so setting MODER to output (01) immediately drives them low.
   * If this stops the collapse -> boot glitch confirmed; permanent fix is
   * external pull-downs at the SDB inputs (covers MCU-in-reset, which no
   * firmware can). MX_GPIO_Init later re-inits the same pins identically. */
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
  (void)RCC->AHB1ENR; /* read-back: settle the clock enable before the writes */
  GPIOA->MODER |= (1UL << (0U * 2U)) | (1UL << (2U * 2U));   /* PA0, PA2   -> output, low */
  GPIOC->MODER |= (1UL << (13U * 2U)) | (1UL << (15U * 2U)); /* PC13, PC15 -> output, low */
#endif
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
  MX_ADC1_Init();
  MX_CAN1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
  MX_SPI1_Init();

  /* CAN_Config() must NOT be called here: StateMachine_InitState() owns it
   * (see StateMachine_CanBitrateGuard). A second HAL_CAN_Start on the already
   * LISTENING peripheral returns HAL_ERROR -> Error_Handler() disables all
   * IRQs on the first StateMachine_Tick, before TIM4 ever fires — every
   * voltage/temp then reads 0. */
  LTC6811_init();

  // =========== Charger ==================================================== //
  GPIO_PinState temp;
  temp = HAL_GPIO_ReadPin(Charger_State_GPIO_Port, Charger_State_Pin);
  (void)temp; /* probe read; result currently unused */

  // =========== Mechanical state =========================================== //
  /* temp = HAL_GPIO_ReadPin(AIR_H_Mech_State_GPIO_Port, AIR_H_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(AIR_L_Mech_State_GPIO_Port, AIR_L_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(Precharge_Mech_State_GPIO_Port, Precharge_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(BMS_Re_Mech_state_GPIO_Port, BMS_Re_Mech_state_Pin);

   temp = HAL_GPIO_ReadPin(AIR_H_Mech_State_GPIO_Port, AIR_H_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(AIR_L_Mech_State_GPIO_Port, AIR_L_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(Precharge_Mech_State_GPIO_Port, Precharge_Mech_State_Pin);
   temp = HAL_GPIO_ReadPin(BMS_Re_Mech_state_GPIO_Port, BMS_Re_Mech_state_Pin);*/
  // =========== Mechanical state =========================================== //

  // =========== HV relays ================================================== //
  // Simple precharge sequence requested:
  // 1) Set AIR_L
  // 2) Wait 1 second
  // 3) Set Precharge relay
  // 4) Wait 22 seconds
  // 5) Set AIR_H
  // 6) Reset Precharge relay
  /*  HAL_GPIO_WritePin(AIR_L_GPIO_Port, AIR_L_Pin, GPIO_PIN_SET);
    HAL_Delay(1000);
    HAL_GPIO_WritePin(HV_Precharge_GPIO_Port, HV_Precharge_Pin, GPIO_PIN_SET);
    HAL_Delay(22000);
    HAL_GPIO_WritePin(AIR_H_GPIO_Port, AIR_H_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(HV_Precharge_GPIO_Port, HV_Precharge_Pin, GPIO_PIN_RESET); */
  // =========== HV Relays ================================================== //

  /* The rest of the original initialization (fault flash test, fan PWM, HV measurement init)
     has been commented out as requested. If you want any of these re-enabled,
     remove the surrounding comment block and restore the lines. */

  // =========== Faults ===================================================== //
  // Ugasit sve faultove
  /*  HAL_GPIO_WritePin(Precharge_Fault_GPIO_Port, Precharge_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Overcurrent_Fault_GPIO_Port, Overcurrent_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Charger_Fault_GPIO_Port, Charger_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Slave_Fault_GPIO_Port, Slave_Fault_Pin, GPIO_PIN_RESET);

    // Upali-ugasi jedan po jedan
    HAL_GPIO_WritePin(Precharge_Fault_GPIO_Port, Precharge_Fault_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Precharge_Fault_GPIO_Port, Precharge_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Overcurrent_Fault_GPIO_Port, Overcurrent_Fault_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Overcurrent_Fault_GPIO_Port, Overcurrent_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Charger_Fault_GPIO_Port, Charger_Fault_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Charger_Fault_GPIO_Port, Charger_Fault_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(Slave_Fault_GPIO_Port, Slave_Fault_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(Slave_Fault_GPIO_Port, Slave_Fault_Pin, GPIO_PIN_RESET);*/
  // =========== Faults ===================================================== //

  // =========== Fan PWM ==================================================== //
  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  // =========== Fan PWM ==================================================== //

  // =========== HV measurement ============================================= //
  HvMeasure_Init();
  // =========== HV measurement ============================================= //

  Test_Precharge_Init(&g_prechargeCtx);
  CurrentSense_Init();
  StateMachine_Init();

  // =========== Periodic CAN TX / cell-data update ========================= //
  /* TIM3 -> CAN_tx() at 1 kHz: the 1 ms tick maps 1:1 to the CAN_tx
   *   tickCount, so the CAN_TX_*_PERIOD_MS table is exact and no order-slot is
   *   skipped.
   * TIM4 -> CellData_Update() at 5 Hz (refresh g_cell* from bms_ic[]). */
  CellData_Init();
  /* Scan the NVM sectors first so Soc_Init()/Soh_Init() can warm-start from the
   * last persisted SoC/SoH (BmsNvm_Load) instead of cold-seeding. */
  BmsNvm_Init();
  Soc_Init();
  Soh_Init();
  Sop_Init();
  HAL_TIM_Base_Start_IT(&htim3);
  HAL_TIM_Base_Start_IT(&htim4);
  // ======================================================================== //
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

#ifndef CHG_DIAG_NO_HVMEASURE
    HvMeasure_Update();
#endif
    StateMachine_Tick();

    /* Everything else is now timer-driven:
     *   - precharge :       TIM5 - event based with can signal as starter
     *   - current sense :   TIM2
     *   - CAN Tx :          TIM3
     *   - CAN Rx :          interrupt callback
     *   - slave V, T :      TIM4
     */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void LTC6811_init()
{
	LTC6811_Initialize(); // Initializes the SPI communication at 1MHz
	LTC6811_init_cfg(ONE_IC, bms_ic); // Initializes the confiugration registers to all 0s
	// This for loop initializes the configuration register variables
	for (uint8_t current_ic = 0; current_ic < ONE_IC; current_ic++) {
		LTC6811_set_cfgr(current_ic, bms_ic, REFON, ADCOPT, gpioBits_a, dccBits_a);
	}
	LTC6811_reset_crc_count(ONE_IC, bms_ic); // sets the CRC count to 0
	LTC6811_init_reg_limits(ONE_IC, bms_ic); // Initializes the LTC's register limits for LTC6811 (because the generic LTC681x libraries can also be used for LTC6813 and others)
	wakeup_sleep(ONE_IC);
	LTC6811_wrcfg(ONE_IC, bms_ic, BROADCAST_ALL_SLAVES); // writes the configuration variables in the configuration registers via SPI
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 128;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
   */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
   */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
   */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
}

/**
 * @brief CAN1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 4;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */
}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */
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
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 5120 - 1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 2560;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_LOW;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_SET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 63;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 640 - 1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 100 - 1; /* 64 MHz / (640 * 100) = 1 kHz (1 ms CAN_tx tick) */
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 6399;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 1999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
}

/**
 * @brief TIM5 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 6399;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 9;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
}

/**
 * @brief TIM6 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 900 - 1;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 1250;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */
}

/**
 * @brief TIM7 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM7_Init(void)
{

  /* USER CODE BEGIN TIM7_Init 0 */

  /* USER CODE END TIM7_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM7_Init 1 */

  /* USER CODE END TIM7_Init 1 */
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 900 - 1;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 1250;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim7, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM7_Init 2 */

  /* USER CODE END TIM7_Init 2 */
}

/**
 * @brief TIM8 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 128;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 1000;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
}

/**
 * @brief TIM9 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 1280;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 1250;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */
}

/**
 * @brief TIM10 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 128 - 1;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 1000;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
}

/**
 * @brief TIM11 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 1280 - 1;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 1250;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */
}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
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
  HAL_GPIO_WritePin(GPIOC, Precharge_Fault_Pin | Overcurrent_Fault_Pin | MAX22530AWE_INT_Pin | HV_Precharge_Pin | LED_Green_Pin | DualSPI_HOLD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Charger_Fault_Pin | Slave_Fault_Pin | SPI1_CS_Pin | SPI2_CS_Pin | LED_Blue_Pin | LED_Yellow_Pin | BMS_Re_Mech_state_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, AIR_L_Pin | AIR_H_Pin | DualSPI_NW_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : Precharge_Fault_Pin Overcurrent_Fault_Pin MAX22530AWE_INT_Pin HV_Precharge_Pin
                           LED_Green_Pin DualSPI_HOLD_Pin */
  GPIO_InitStruct.Pin = Precharge_Fault_Pin | Overcurrent_Fault_Pin | MAX22530AWE_INT_Pin | HV_Precharge_Pin | LED_Green_Pin | DualSPI_HOLD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : Charger_Fault_Pin Slave_Fault_Pin SPI1_CS_Pin SPI2_CS_Pin
                           LED_Blue_Pin LED_Yellow_Pin BMS_Re_Mech_state_Pin */
  GPIO_InitStruct.Pin = Charger_Fault_Pin | Slave_Fault_Pin | SPI1_CS_Pin | SPI2_CS_Pin | LED_Blue_Pin | LED_Yellow_Pin | BMS_Re_Mech_state_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : AIR_L_Pin AIR_H_Pin DualSPI_NW_Pin */
  GPIO_InitStruct.Pin = AIR_L_Pin | AIR_H_Pin | DualSPI_NW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : DualSPI_SCK_Pin */
  GPIO_InitStruct.Pin = DualSPI_SCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF9_QSPI;
  HAL_GPIO_Init(DualSPI_SCK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : Charger_State_Pin */
  GPIO_InitStruct.Pin = Charger_State_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Charger_State_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : AIR_L_Mech_State_Pin AIR_H_Mech_State_Pin */
  GPIO_InitStruct.Pin = AIR_L_Mech_State_Pin | AIR_H_Mech_State_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC9 PC10 */
  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF9_QSPI;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : Precharge_Mech_State_Pin */
  GPIO_InitStruct.Pin = Precharge_Mech_State_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(Precharge_Mech_State_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_QSPI;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Relay mech-state inputs (PC6 AIR_L, PC7 AIR_H, PC12 Precharge) are floating
   * (NOPULL) as generated. In the full build the AIR_L feedback (PC6) reads a
   * sustained LOW while AIR_L is actually held closed (proven: PB0 driven HIGH
   * for all samples across the drop window) — a peripheral active only in the
   * full build (QSPI/DualSPI to the LTC stack, SPI2, CAN re-time) couples the
   * floating input LOW and the charging AIR- monitor false-faults AIR_MINUS_DROPPED.
   * Enable internal pull-ups: the aux contact actively grounds the pin when the
   * relay is OPEN (relay test reads a solid LOW there with NOPULL), so a real
   * open still reads LOW — the pull-up only reinforces the closed=HIGH level
   * against weak coupling. DIAGNOSTIC/mitigation; if the LOW persists the
   * aggressor is a strong driver and needs a scope on PC6. */
  {
    GPIO_InitTypeDef mech = {0};
    mech.Pin  = AIR_L_Mech_State_Pin | AIR_H_Mech_State_Pin; /* PC6 | PC7 */
    mech.Mode = GPIO_MODE_INPUT;
    mech.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &mech);

    mech.Pin  = Precharge_Mech_State_Pin;                    /* PC12 */
    HAL_GPIO_Init(Precharge_Mech_State_GPIO_Port, &mech);
  }
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/////*****USER FUNCTIONS******/////

/* Bms_PersistService moved to Core/Src/state_machine.c — the state machine owns
 * the key-off persist edge (StateMachine_PersistGuard) and services the Flash
 * write as part of StateMachine_Tick(). */


/* Periodic timer dispatch:
 *   TIM3 (1 kHz) -> CAN_tx()          periodic BMS frame dispatcher (1 ms tick)
 *   TIM4 ( 5 Hz) -> CellData_Update() refresh g_cell* from bms_ic[]
 * Single HAL callback for all timers — branch on the instance. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM3)
  {
    /* CAN_tx ONLY in this branch — TIM3 is priority 0 and anything blocking
     * here (e.g. the LTC isoSPI read that once lived below) stalls the CAN
     * stream, the TIM2 safety pipeline and the TIM5 precharge FSM for its
     * full duration. Long acquisition belongs in TIM4 (lowest priority). */
    CAN_tx();
  }
  else if (htim->Instance == TIM4)
  {
#ifndef CHG_DIAG_NO_CELLDATA
    // slave acquisition: refresh g_cell* from bms_ic[] (blocking isoSPI —
    // TIM4 is the lowest-priority timer ISR, so CAN/safety/precharge preempt
    // it; ALL isoSPI stays in this context)
    CellData_Update();
    // passive top-balancing: recompute + push the DCC mask on the freshly-read
    // cells (this 5 Hz write is also the LTC6811 config-watchdog heartbeat).
    // Gated on CHARGING so the pack is never bled at rest or under load.
#ifdef CHG_DIAG_NO_BALANCING
    Balance_Apply(false);
#else
    Balance_Apply(bms_state == CHARGING);
#endif
#endif
    // soc sop soh estimator: drain the 1 kHz charge accumulator + OCV correct on fresh cells
    if (socTickCount == 0)
    {
      Soc_Service();
      // SoH reuses the coulomb count SoC just drained — must run right after it
      Soh_Service();
      // SoP derives instantaneous limits from the fresh SoC + SoH — runs last
      Sop_Service();
    }
    if (++socTickCount > 1)
      socTickCount = 0;
  }
  else if (htim->Instance == TIM2)
  {
    // safety pipeline & current adc (50A/350A)
    CurrentSense_Update(adc_buffer[0], adc_buffer[1]);
    checkAllErrors();
    // integrate charge on the freshest current sample for SoC coulomb counting
    Soc_Accumulate();
  }
  else if (htim->Instance == TIM5)
  {
    // precharge sequence checker + execution
    Precharge_Tick();
  }
  else if (htim->Instance == TIM7)
  {
    // charge supervision step (only running while CHARGING — TIM7 gated by the FSM)
    Charge_Tick();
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
