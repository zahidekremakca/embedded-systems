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
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  SENSOR_STATUS_NORMAL      = 0U, /* 3.6 - 20.5 mA normal calisma araligi */
  SENSOR_STATUS_WIRE_BREAK  = 1U, /* < 3.6 mA kablo kopuk veya 24V kapali */
  SENSOR_STATUS_OUT_OF_RANGE = 2U, /* > 20.5 mA menzil disi / sensor hatasi */
  SENSOR_STATUS_ADC_ERROR   = 3U  /* ADC donusum zaman asimi / donanim hatasi */
} SensorStatus_t;

/* Kayan ortalama (Moving Average) filtresi icin dairesel tampon yapisi */
#define PA3_FILTER_SIZE          16U

typedef struct
{
  uint32_t buffer[PA3_FILTER_SIZE]; /* Son N ham ADC ornegini tutan dairesel dizi */
  uint32_t sum;                     /* Dizideki gecerli orneklerin anlik toplami */
  uint8_t  index;                   /* Bir sonraki ornegin yazilacagi konum */
  uint8_t  count;                   /* Ilk dolumda (0..N) kac ornek biriktigi */
} MovingAvgFilter_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_FULL_SCALE_COUNTS    65535.0f
#define ADC_VREF_VOLTS           3.292f  /* 2-nokta kalibrasyon (78.60 mm & 135.48 mm) */

/* PA3 (ADC1_INP15): 4-20 mA sensor + 108 Ohm sont direnc (4mA=0.432V, 20mA=2.160V) */
#define SHUNT_RESISTOR_OHM       108.0f
#define CURRENT_CAL_OFFSET_MA    (-0.026f) /* 2-nokta sifir ofset duzeltmesi */
#define CURRENT_MIN_NORMAL_MA    4.0f
#define CURRENT_SPAN_MA          16.0f
#define CURRENT_FAULT_LOW_MA     3.6f
#define CURRENT_FAULT_HIGH_MA    20.5f

/* Mesafe olcekleme: 4 mA -> 50 mm, 20 mA -> 150 mm (ters yonlu ise iki degeri yer degistirin) */
#define SENSOR_DIST_AT_4MA_MM    50.0f
#define SENSOR_DIST_AT_20MA_MM   150.0f

/* PA4 (ADC1_INP18): 0-3.3V akim sensoru (0V = 0A, 13 mV/A = 0.013 V/A) */
#define PA4_SENSITIVITY_V_PER_A  0.013f
#define PA4_ZERO_OFFSET_VOLTS    0.000f

#define ADC_POLL_TIMEOUT_MS      10U
#define SAMPLE_PERIOD_MS         25U  /* 25 ms = 1.25 x 50Hz periyodu (4 ornekte 50/100Hz bastirma) */
#define LOG_PERIOD_MS            500U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

__IO uint32_t BspButtonState = BUTTON_RELEASED;
ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN PV */
/* PA3: 4-20 mA endustriyel sensor degiskenleri */
volatile uint32_t adc_raw = 0U;          /* Anlik (filtresiz) ham ADC degeri */
volatile uint32_t adc_raw_filtered = 0U; /* 16 orneklik kayan ortalama sonucu */
volatile float voltage = 0.0f;
volatile float current_mA = 0.0f;
volatile float sensor_percent = 0.0f;
volatile float distance_mm = 0.0f;
volatile uint8_t sensor_status = SENSOR_STATUS_NORMAL;

static MovingAvgFilter_t pa3_filter = {0};

/* PA4: 0-3.3V (13 mV/A) akim sensoru degiskenleri */
volatile uint32_t pa4_adc_raw = 0U;
volatile float pa4_voltage = 0.0f;
volatile float pa4_current_A = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef ADC1_ReadChannel(uint32_t channel, uint32_t *raw_out);
static void MovingAvg_Reset(MovingAvgFilter_t *filter);
static uint32_t MovingAvg_Update(MovingAvgFilter_t *filter, uint32_t sample);
static float Sensor_CurrentToDistanceMm(float curr_mA);
static void Sensor_UpdateLeds(SensorStatus_t status);
static void Sensor_SendSerialLog(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static HAL_StatusTypeDef ADC1_ReadChannel(uint32_t channel, uint32_t *raw_out)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_387CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_ADC_Start(&hadc1) != HAL_OK)
  {
    return HAL_ERROR;
  }

  if (HAL_ADC_PollForConversion(&hadc1, ADC_POLL_TIMEOUT_MS) != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc1);
    return HAL_TIMEOUT;
  }

  *raw_out = HAL_ADC_GetValue(&hadc1);
  return HAL_OK;
}

static void MovingAvg_Reset(MovingAvgFilter_t *filter)
{
  memset(filter, 0, sizeof(*filter));
}

static uint32_t MovingAvg_Update(MovingAvgFilter_t *filter, uint32_t sample)
{
  if (filter->count < PA3_FILTER_SIZE)
  {
    /* Tampon henuz dolmadi: sadece ekle, ilk ornekte bile gercek degere yakin basla */
    filter->buffer[filter->index] = sample;
    filter->sum += sample;
    filter->count++;
  }
  else
  {
    /* Tampon dolu: en eski ornegi toplamdan cikar, yenisini yerine yaz (O(1) islem) */
    filter->sum -= filter->buffer[filter->index];
    filter->buffer[filter->index] = sample;
    filter->sum += sample;
  }

  filter->index = (uint8_t)((filter->index + 1U) % PA3_FILTER_SIZE);

  /* Tam sayi bolmede yarim LSB yuvarlama (+count/2) ile ortalama dondur */
  return (filter->sum + (filter->count / 2U)) / filter->count;
}

static float Sensor_CurrentToDistanceMm(float curr_mA)
{
  float ratio = (curr_mA - CURRENT_MIN_NORMAL_MA) / CURRENT_SPAN_MA;
  if (ratio < 0.0f)
  {
    ratio = 0.0f;
  }
  else if (ratio > 1.0f)
  {
    ratio = 1.0f;
  }

  return SENSOR_DIST_AT_4MA_MM + ratio * (SENSOR_DIST_AT_20MA_MM - SENSOR_DIST_AT_4MA_MM);
}

static void Sensor_UpdateLeds(SensorStatus_t status)
{
  switch (status)
  {
    case SENSOR_STATUS_NORMAL:
      BSP_LED_On(LED_GREEN);
      BSP_LED_Off(LED_YELLOW);
      BSP_LED_Off(LED_RED);
      break;

    case SENSOR_STATUS_WIRE_BREAK:
      BSP_LED_Off(LED_GREEN);
      BSP_LED_Off(LED_YELLOW);
      BSP_LED_On(LED_RED);
      break;

    case SENSOR_STATUS_OUT_OF_RANGE:
      BSP_LED_Off(LED_GREEN);
      BSP_LED_On(LED_YELLOW);
      BSP_LED_Off(LED_RED);
      break;

    case SENSOR_STATUS_ADC_ERROR:
    default:
      BSP_LED_Off(LED_GREEN);
      BSP_LED_On(LED_YELLOW);
      BSP_LED_On(LED_RED);
      break;
  }
}

static void Sensor_SendSerialLog(void)
{
  char msg[192];
  const char *status_str = "NORMAL";

  if (sensor_status == SENSOR_STATUS_WIRE_BREAK)
  {
    status_str = "KABLO_KOPUK";
  }
  else if (sensor_status == SENSOR_STATUS_OUT_OF_RANGE)
  {
    status_str = "MENZIL_DISI";
  }
  else if (sensor_status == SENSOR_STATUS_ADC_ERROR)
  {
    status_str = "ADC_HATA";
  }

  uint32_t mv = (uint32_t)(voltage * 1000.0f + 0.5f);
  uint32_t ua = (uint32_t)(current_mA * 1000.0f + 0.5f);
  uint32_t dist_x100 = (uint32_t)(distance_mm * 100.0f + 0.5f);
  int32_t pct_x10 = (int32_t)(sensor_percent * 10.0f + (sensor_percent >= 0.0f ? 0.5f : -0.5f));
  char pct_sign = (pct_x10 < 0) ? '-' : ' ';
  uint32_t pct_abs = (uint32_t)((pct_x10 < 0) ? -pct_x10 : pct_x10);

  uint32_t pa4_mv = (uint32_t)(pa4_voltage * 1000.0f + 0.5f);
  uint32_t pa4_ca = (uint32_t)(pa4_current_A * 100.0f + 0.5f);

  int len = snprintf(msg, sizeof(msg),
                     "[PA3] RAW:%5lu FLT:%5lu V:%lu.%03luV I:%2lu.%03lumA D:%3lu.%02lumm %%%c%lu.%01lu (%s) | [PA4] RAW:%5lu V:%lu.%03luV I:%3lu.%02luA\r\n",
                     (unsigned long)adc_raw,
                     (unsigned long)adc_raw_filtered,
                     (unsigned long)(mv / 1000U), (unsigned long)(mv % 1000U),
                     (unsigned long)(ua / 1000U), (unsigned long)(ua % 1000U),
                     (unsigned long)(dist_x100 / 100U), (unsigned long)(dist_x100 % 100U),
                     pct_sign, (unsigned long)(pct_abs / 10U), (unsigned long)(pct_abs % 10U),
                     status_str,
                     (unsigned long)pa4_adc_raw,
                     (unsigned long)(pa4_mv / 1000U), (unsigned long)(pa4_mv % 1000U),
                     (unsigned long)(pa4_ca / 100U), (unsigned long)(pa4_ca % 100U));

  if (len > 0)
  {
    uint16_t tx_len = (len < (int)sizeof(msg)) ? (uint16_t)len : (uint16_t)(sizeof(msg) - 1U);
    (void)HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t *)msg, tx_len, 50U);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);
  BSP_LED_Init(LED_YELLOW);
  BSP_LED_Init(LED_RED);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* USER CODE BEGIN BSP */
  COM_InitTypeDef com_init = {
    .BaudRate   = 115200U,
    .WordLength = COM_WORDLENGTH_8B,
    .StopBits   = COM_STOPBITS_1,
    .Parity     = COM_PARITY_NONE,
    .HwFlowCtl  = COM_HWCONTROL_NONE
  };
  (void)BSP_COM_Init(COM1, &com_init);

  const char *boot_msg = "\r\n--- STM32H7A3 Analog Okuma Basladi (PA3: 4-20mA / 108 Ohm / 50-150mm | PA4: 13mV/A Akim) ---\r\n";
  (void)HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t *)boot_msg, (uint16_t)strlen(boot_msg), 100U);

  uint32_t last_log_tick = 0U;
  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (BspButtonState == BUTTON_PRESSED)
    {
      BspButtonState = BUTTON_RELEASED;
      (void)HAL_ADC_Stop(&hadc1);
      if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) == HAL_OK)
      {
        MovingAvg_Reset(&pa3_filter);
        const char *cal_msg = "[BILGI] ADC yeniden kalibre edildi, filtre sifirlandi.\r\n";
        (void)HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t *)cal_msg, (uint16_t)strlen(cal_msg), 50U);
      }
    }

    /* 1) PA3 (ADC1_INP15) - 4-20 mA sensor okuma + kayan ortalama filtresi */
    uint32_t raw_pa3 = 0U;
    if (ADC1_ReadChannel(ADC_CHANNEL_15, &raw_pa3) == HAL_OK)
    {
      adc_raw = raw_pa3;
      adc_raw_filtered = MovingAvg_Update(&pa3_filter, raw_pa3);
      voltage = ((float)adc_raw_filtered / ADC_FULL_SCALE_COUNTS) * ADC_VREF_VOLTS;
      current_mA = ((voltage / SHUNT_RESISTOR_OHM) * 1000.0f) + CURRENT_CAL_OFFSET_MA;
      if (current_mA < 0.0f)
      {
        current_mA = 0.0f;
      }
      sensor_percent = ((current_mA - CURRENT_MIN_NORMAL_MA) / CURRENT_SPAN_MA) * 100.0f;
      distance_mm = Sensor_CurrentToDistanceMm(current_mA);

      if (current_mA < CURRENT_FAULT_LOW_MA)
      {
        sensor_status = SENSOR_STATUS_WIRE_BREAK;
      }
      else if (current_mA > CURRENT_FAULT_HIGH_MA)
      {
        sensor_status = SENSOR_STATUS_OUT_OF_RANGE;
      }
      else
      {
        sensor_status = SENSOR_STATUS_NORMAL;
      }
    }
    else
    {
      sensor_status = SENSOR_STATUS_ADC_ERROR;
    }

    /* 2) PA4 (ADC1_INP18) - 0-3.3V (13 mV/A) akim sensoru okuma */
    uint32_t raw_pa4 = 0U;
    if (ADC1_ReadChannel(ADC_CHANNEL_18, &raw_pa4) == HAL_OK)
    {
      pa4_adc_raw = raw_pa4;
      pa4_voltage = ((float)pa4_adc_raw / ADC_FULL_SCALE_COUNTS) * ADC_VREF_VOLTS;
      float net_voltage = pa4_voltage - PA4_ZERO_OFFSET_VOLTS;
      if (net_voltage < 0.0f)
      {
        net_voltage = 0.0f;
      }
      pa4_current_A = net_voltage / PA4_SENSITIVITY_V_PER_A;
    }

    Sensor_UpdateLeds((SensorStatus_t)sensor_status);

    uint32_t now = HAL_GetTick();
    if ((now - last_log_tick) >= LOG_PERIOD_MS)
    {
      last_log_tick = now;
      Sensor_SendSerialLog();
    }

    HAL_Delay(SAMPLE_PERIOD_MS);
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

  /*AXI clock gating */
  RCC->CKGAENR = 0xE003FFFF;

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_16B;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = 16;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_387CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* PA4 (ADC1_INP18) kanalini da on-secime (PCSEL) ve ornekleme suresine dahil et */
  sConfig.Channel = ADC_CHANNEL_18;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfig.Channel = ADC_CHANNEL_15;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END ADC1_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pins : STLINK_RX_Pin STLINK_TX_Pin */
  GPIO_InitStruct.Pin = STLINK_RX_Pin|STLINK_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief BSP Push Button callback
  * @param Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    BspButtonState = BUTTON_PRESSED;
  }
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
