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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdbool.h"
#include "math.h"
#include "string.h"
#include "modbusSlave.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_CHANNEL_COUNT 14
#define ADC_SAMPLING 60
#define RX_READY 		(1U << 0)
#define FAULT_OV_BIT	(1U << FAULT_OV)
#define FAULT_UV_BIT	(1U << FAULT_UV)
#define FAULT_ACFF_BIT	(1U << FAULT_ACFF)
#define FAULT_RCT_BIT	(1U << FAULT_RCT)
#define FAULT_FF_BIT	(1U << FAULT_FF)
#define FAULT_EF_BIT	(1U << FAULT_EF)

#define ALL_FAULT_BITS	(FAULT_OV_BIT | FAULT_UV_BIT | FAULT_ACFF_BIT | FAULT_RCT_BIT | FAULT_FF_BIT | FAULT_EF_BIT)

typedef struct
{
    float value[ADC_CHANNEL_COUNT];
} adc_data_t;

typedef enum
{
	MODE_AUTO,
	MODE_MANUAL,
	MODE_FLOAT
} system_mode_t;

typedef enum
{
	FAULT_OV,
	FAULT_UV,
	FAULT_ACFF,
	FAULT_RCT,
	FAULT_FF,
	FAULT_EF,
	FAULT_COUNT
} fault_t;
volatile system_mode_t currentmode = MODE_AUTO;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ADCTask */
osThreadId_t ADCTaskHandle;
const osThreadAttr_t ADCTask_attributes = {
  .name = "ADCTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal6,
};
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for InputTask */
osThreadId_t InputTaskHandle;
const osThreadAttr_t InputTask_attributes = {
  .name = "InputTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal4,
};
/* Definitions for FaultTask */
osThreadId_t FaultTaskHandle;
const osThreadAttr_t FaultTask_attributes = {
  .name = "FaultTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh5,
};
/* Definitions for ModbusTask */
osThreadId_t ModbusTaskHandle;
const osThreadAttr_t ModbusTask_attributes = {
  .name = "ModbusTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal7,
};
/* Definitions for adcQueue */
osMessageQueueId_t adcQueueHandle;
const osMessageQueueAttr_t adcQueue_attributes = {
  .name = "adcQueue"
};
/* Definitions for BoostTimer */
osTimerId_t BoostTimerHandle;
const osTimerAttr_t BoostTimer_attributes = {
  .name = "BoostTimer"
};
/* Definitions for faultEvent */
osEventFlagsId_t faultEventHandle;
const osEventFlagsAttr_t faultEvent_attributes = {
  .name = "faultEvent"
};
/* USER CODE BEGIN PV */
uint16_t bit[ADC_CHANNEL_COUNT];
uint32_t total[ADC_CHANNEL_COUNT];
float adc_val[ADC_CHANNEL_COUNT];
int b,l;
uint8_t ev;
int check;

uint8_t SLAVEID  = 7;

uint8_t RxData[256];
uint8_t TxData[256];

uint16_t holding_registers[50];
uint16_t input_registers[50];
uint16_t coils[20];
uint8_t Inputs_Database[25];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
void StartDefaultTask(void *argument);
void StartADCTask(void *argument);
void StartControlTask(void *argument);
void StartInputTask(void *argument);
void StartFaultTask(void *argument);
void StartModbusTask(void *argument);
void BoostTimerCallback(void *argument);

/* USER CODE BEGIN PFP */
uint32_t channel_id[ADC_CHANNEL_COUNT] = {ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_4, ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8, ADC_CHANNEL_9, ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14, ADC_CHANNEL_15};
bool fault_active[FAULT_COUNT];
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	osThreadFlagsSet(ModbusTaskHandle, RX_READY);
	HAL_UARTEx_ReceiveToIdle_IT(&huart2, RxData, 256);
}

void ADC_Select(uint8_t adcid)
{
    if (adcid >= ADC_CHANNEL_COUNT) return;

	ADC_ChannelConfTypeDef sConfig = {0};

	sConfig.Channel = channel_id[adcid];
	sConfig.Rank = 1;
	sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}
}

void ADC_Read_All()
{
	for (int i = 0; i<ADC_CHANNEL_COUNT; i++)
	{
		ADC_Select(i);
		for (int j = 0; j<ADC_SAMPLING; j++)
		{
			HAL_ADC_Start(&hadc1);
			HAL_ADC_PollForConversion(&hadc1, 1000);
			bit[i] = HAL_ADC_GetValue(&hadc1);
			total[i] = total[i] + bit[i];
			HAL_ADC_Stop(&hadc1);
		}
		adc_val[i] = (float)total[i]/ADC_SAMPLING;
		total[i] = 0;

		osDelay(1);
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
  memset(fault_active, 0, sizeof(fault_active));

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
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* creation of BoostTimer */
  BoostTimerHandle = osTimerNew(BoostTimerCallback, osTimerPeriodic, NULL, &BoostTimer_attributes);

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of adcQueue */
  adcQueueHandle = osMessageQueueNew (4, sizeof(adc_data_t), &adcQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of ADCTask */
  ADCTaskHandle = osThreadNew(StartADCTask, NULL, &ADCTask_attributes);

  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* creation of InputTask */
  InputTaskHandle = osThreadNew(StartInputTask, NULL, &InputTask_attributes);

  /* creation of FaultTask */
  faultEventHandle = osEventFlagsNew(&faultEvent_attributes);

  FaultTaskHandle = osThreadNew(StartFaultTask, NULL, &FaultTask_attributes);

  /* creation of ModbusTask */
  ModbusTaskHandle = osThreadNew(StartModbusTask, NULL, &ModbusTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */

  HAL_UARTEx_ReceiveToIdle_IT(&huart2, RxData, 256);
  /* USER CODE END RTOS_THREADS */

  /* Create the event(s) */
  /* creation of faultEvent */


  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 14;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart2.Init.BaudRate = 9600;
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, TX_EN_Pin|ANN_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Q8_GPIO_Port, Q8_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, Q16_Pin|Q7_Pin|Q15_Pin|Q6_Pin
                          |Q14_Pin|Q5_Pin|Q13_Pin|Q4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, Q3_Pin|Q2_Pin|Q12_Pin|Q11_Pin
                          |Q9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Q1_Pin|Q10_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : TX_EN_Pin ANN_EN_Pin */
  GPIO_InitStruct.Pin = TX_EN_Pin|ANN_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : BUTTON_Pin BUTTON1_Pin BUTTON2_Pin D10_Pin
                           D4_Pin D3_Pin D2_Pin */
  GPIO_InitStruct.Pin = BUTTON_Pin|BUTTON1_Pin|BUTTON2_Pin|D10_Pin
                          |D4_Pin|D3_Pin|D2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : Q8_Pin */
  GPIO_InitStruct.Pin = Q8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Q8_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Q16_Pin Q7_Pin Q15_Pin Q6_Pin
                           Q14_Pin Q5_Pin Q13_Pin Q4_Pin */
  GPIO_InitStruct.Pin = Q16_Pin|Q7_Pin|Q15_Pin|Q6_Pin
                          |Q14_Pin|Q5_Pin|Q13_Pin|Q4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : Q3_Pin Q2_Pin Q12_Pin Q11_Pin
                           Q9_Pin */
  GPIO_InitStruct.Pin = Q3_Pin|Q2_Pin|Q12_Pin|Q11_Pin
                          |Q9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : Q1_Pin Q10_Pin */
  GPIO_InitStruct.Pin = Q1_Pin|Q10_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : D16_Pin D15_Pin */
  GPIO_InitStruct.Pin = D16_Pin|D15_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : D8_Pin D7_Pin D14_Pin D13_Pin
                           D6_Pin D12_Pin D5_Pin D11_Pin */
  GPIO_InitStruct.Pin = D8_Pin|D7_Pin|D14_Pin|D13_Pin
                          |D6_Pin|D12_Pin|D5_Pin|D11_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : D1_Pin D9_Pin */
  GPIO_InitStruct.Pin = D1_Pin|D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartADCTask */
/**
* @brief Function implementing the ADCTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartADCTask */
void StartADCTask(void *argument)
{
  /* USER CODE BEGIN StartADCTask */
   uint32_t nextWakeTick;
   adc_data_t adcData;

   nextWakeTick = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
	  ADC_Read_All();
	  for (uint8_t p = 0; p< ADC_CHANNEL_COUNT; p++)
	  {
		  adcData.value[p] = adc_val[p];
	  }

	  osMessageQueuePut(adcQueueHandle, &adcData, 0, 0);

	  nextWakeTick+=10;
	  osDelayUntil(nextWakeTick);

  }
  /* USER CODE END StartADCTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief Function implementing the ControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  int bst_bit = 1;
  adc_data_t adcData;
  /* Infinite loop */
  for(;;)
  {
	  osMessageQueueGet(adcQueueHandle, &adcData, NULL, osWaitForever);

	  float charger_voltage = (adcData.value[0]*200)/4096;
	  float load_voltage = (adcData.value[1]*200)/4096;
	  float battery_voltage = (adcData.value[2]*200)/4096;
	  float battery_current = (adcData.value[3]*50)/4096;
	  float total_current = (adcData.value[4]*50)/4096;
	  float earth_voltage = (adcData.value[5]*100)/4096;

	  switch (currentmode)
	  {
	  default:
	      HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
	      break;

	  case MODE_AUTO:
		  if (battery_voltage<=104)
		  {
			  osTimerStart(BoostTimerHandle, 15000);
		  }
		  else if (battery_voltage > 127)
		  {
			  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
		  }
		  else
		  {
			  osTimerStop(BoostTimerHandle);
		  }
		  bst_bit = 1;
		  break;

	  case MODE_FLOAT:
		  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
		  bst_bit = 1;
	  	  break;

	  case MODE_MANUAL:
		  if (bst_bit == 1)
		  {
			  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_RESET);
		  }
		  if (battery_voltage>=127)
		  {
			  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_SET);
			  bst_bit = 0;
		  }
		  break;
	  }

	  if (load_voltage > 130)		//Over Voltage
	  {
		  if (!fault_active[FAULT_OV])
		  {
			  fault_active[FAULT_OV] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_OV_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_OV] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_OV_BIT);
	  }

	  if (load_voltage < 104)		//Under Voltage
	  {
		  if (!fault_active[FAULT_UV])
		  {
			  fault_active[FAULT_UV] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_UV_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_UV] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_UV_BIT);
	  }

	  if (HAL_GPIO_ReadPin(D3_GPIO_Port, D3_Pin) == GPIO_PIN_RESET) 	// AC FAIL
	  {
		  if (!fault_active[FAULT_ACFF])
		  {
			  fault_active[FAULT_ACFF] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_ACFF_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_ACFF] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_ACFF_BIT);
	  }

	  if (HAL_GPIO_ReadPin(D4_GPIO_Port, D4_Pin) == GPIO_PIN_RESET) 	// Rect MCB Trip
	  {
		  if (!fault_active[FAULT_RCT])
		  {
			  fault_active[FAULT_RCT] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_RCT_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_RCT] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_RCT_BIT);
	  }

	  if (HAL_GPIO_ReadPin(D5_GPIO_Port, D5_Pin) == GPIO_PIN_RESET) 	// FUSE FAIL
	  {
		  if (!fault_active[FAULT_FF])
		  {
			  fault_active[FAULT_FF] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_FF_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_FF] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_FF_BIT);
	  }

	  ev = fabs((load_voltage/2) - earth_voltage);

	  if (ev > 10)	// Earth Fault
	  {
		  if (!fault_active[FAULT_EF])
		  {
			  fault_active[FAULT_EF] = true;
			  osEventFlagsSet(faultEventHandle, FAULT_EF_BIT);
		  }
	  }
	  else
	  {
		  fault_active[FAULT_EF] = false;
		  osEventFlagsClear(faultEventHandle, FAULT_EF_BIT);
	  }

  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartInputTask */
/**
* @brief Function implementing the InputTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartInputTask */
void StartInputTask(void *argument)
{
  /* USER CODE BEGIN StartInputTask */
  /* Infinite loop */
  for(;;)
  {
	if (HAL_GPIO_ReadPin(D1_GPIO_Port, D1_Pin) == GPIO_PIN_RESET)
	{
		currentmode = MODE_MANUAL;
	}
	else if (HAL_GPIO_ReadPin(D2_GPIO_Port, D2_Pin) == GPIO_PIN_RESET)
	{
		currentmode = MODE_FLOAT;
	}
	else
	{
		currentmode = MODE_AUTO;
	}
    osDelay(20);
  }
  /* USER CODE END StartInputTask */
}

/* USER CODE BEGIN Header_StartFaultTask */
/**
* @brief Function implementing the FaultTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFaultTask */
void StartFaultTask(void *argument)
{
  /* USER CODE BEGIN StartFaultTask */
  /* Infinite loop */
  for(;;)
  {
	uint32_t flags = osEventFlagsWait(faultEventHandle, ALL_FAULT_BITS, osFlagsWaitAny, osWaitForever);

	if(flags & FAULT_OV_BIT)
	{
		//handle OV
	}
	if(flags & FAULT_UV_BIT)
	{
		//handle UV
	}
	if(flags & FAULT_ACFF_BIT)
	{
		//handle ACFF
	}
	if(flags & FAULT_RCT_BIT)
	{
		//handle RCT
	}
	if(flags & FAULT_FF_BIT)
	{
		//handle FF
	}
	if(flags & FAULT_EF_BIT)
	{
		//handle EF
	}
  }
  /* USER CODE END StartFaultTask */
}

/* USER CODE BEGIN Header_StartModbusTask */
/**
* @brief Function implementing the ModbusTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartModbusTask */
void StartModbusTask(void *argument)
{
  /* USER CODE BEGIN StartModbusTask */


  /* Infinite loop */
  for(;;)
  {
	  osThreadFlagsWait(RX_READY, osFlagsWaitAny, osWaitForever);

	  if (RxData[0] == SLAVEID)
	  	{
	  		switch (RxData[1]){
	  		case 0x03:
	  			readHoldingRegs();
	  			break;
	  		case 0x04:
	  			readInputRegs();
	  			break;
	  		case 0x05:
	  			writeSingleCoil();
	  			break;
	  		case 0x02:
	  			readInputs();
	  			break;
	  		default:
	  			break;
	  		}
	  	}
  }
  /* USER CODE END StartModbusTask */
}

/* BoostTimerCallback function */
void BoostTimerCallback(void *argument)
{
  /* USER CODE BEGIN BoostTimerCallback */
	  HAL_GPIO_WritePin(Q1_GPIO_Port, Q1_Pin, GPIO_PIN_RESET);
  /* USER CODE END BoostTimerCallback */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
