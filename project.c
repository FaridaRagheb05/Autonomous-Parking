/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "semphr.h"
#include "queue.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
uint8_t rxdata, buffertoRQ, bufferfromRQ;
uint8_t error = 'e';
BaseType_t dummy = pdFALSE;

// --- MASTER SAFETY SWITCHES ---
volatile uint8_t robot_active = 0; // 0 = Waiting for Bluetooth 'P', 1 = Live and scanning
volatile uint8_t is_parking = 0;   // 1 = Currently parking, looking for front wall!

// --- SENSOR VARIABLES ---
volatile uint8_t is_safe_to_move = 1; // 1 = clear path, 0 = obstacle!
uint32_t local_time = 0;
uint16_t distance_front_cm = 0;
uint16_t distance_right_cm = 0;
volatile uint8_t first_turn_triggered = 0; 

// --- GAP TIMING VARIABLES ---
volatile uint8_t in_gap_tracking = 0; // 1 if we are currently measuring a gap, 0 otherwise
uint32_t gap_start_time = 0;          // Stores the exact millisecond the gap started
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for motorTask */
osThreadId_t motorTaskHandle;
const osThreadAttr_t motorTask_attributes = {
  .name = "motorTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for uartTask */
osThreadId_t uartTaskHandle;
const osThreadAttr_t uartTask_attributes = {
  .name = "uartTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for TaskDistance */
osThreadId_t TaskDistanceHandle;
const osThreadAttr_t TaskDistance_attributes = {
  .name = "TaskDistance",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myQueue01 */
osMessageQueueId_t myQueue01Handle;
const osMessageQueueAttr_t myQueue01_attributes = {
  .name = "myQueue01"
};
/* Definitions for myBinarySem01 */
osSemaphoreId_t myBinarySem01Handle;
const osSemaphoreAttr_t myBinarySem01_attributes = {
  .name = "myBinarySem01"
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void delay_us(uint16_t us)
{
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        HAL_UART_AbortReceive_IT(&huart1);
        xSemaphoreGiveFromISR(myBinarySem01Handle, &dummy);
    }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);
  /* USER CODE END 2 */

  osKernelInitialize();

  myBinarySem01Handle = osSemaphoreNew(1, 0, &myBinarySem01_attributes);
  myQueue01Handle = osMessageQueueNew (16, sizeof(uint8_t), &myQueue01_attributes);

  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  motorTaskHandle = osThreadNew(StartTask02, NULL, &motorTask_attributes);
  uartTaskHandle = osThreadNew(StartTask03, NULL, &uartTask_attributes);
  TaskDistanceHandle = osThreadNew(StartTask04, NULL, &TaskDistance_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  HAL_UART_Receive_IT(&huart1, &rxdata, 1);
  /* USER CODE END RTOS_EVENTS */

  osKernelStart();
  while (1)
  {
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 16;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_RCCEx_EnableMSIPLLMode();
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 31;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 19200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* --- PA6 CONFIGURED FOR ACTIVE BUZZER (SIMPLE DIGITAL OUTPUT) --- */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET); // Start with buzzer OFF
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  /* ---------------------------------------------------------------- */

  /* --- PORT B INITIALIZATION (Front Sensor) --- */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* --- PORT A INITIALIZATION (Right Sensor) --- */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

/* USER CODE BEGIN Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  for(;;)
  {
    osDelay(1);
  }
}

/* USER CODE BEGIN Header_StartTask02 */
void StartTask02(void *argument)
{
  uint8_t move_forward_cmd[4]  = {0xC2, 0x30, 0xCA, 0x30};
  uint8_t stop_cmd[4]          = {0xC2, 0x00, 0xCA, 0x00};
  uint8_t move_backward_cmd[4] = {0xC1, 0x30, 0xC9, 0x30}; 

  for(;;)
  {
    if(xQueueReceive(myQueue01Handle, &bufferfromRQ, portMAX_DELAY) == pdPASS)
    {
      if(bufferfromRQ == 'p' || bufferfromRQ == 'P')
      {
        robot_active = 1;         
        first_turn_triggered = 0; 
        is_parking = 0;           
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET); // Ensure Buzzer OFF

        if(is_safe_to_move == 1) {
          HAL_UART_Transmit(&huart2, move_forward_cmd, 4, 100);
        }
      }
      else if(bufferfromRQ == 'S')
      {
        robot_active = 0;         
        is_parking = 0;           
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET); // Turn Buzzer OFF when stopped!
        HAL_UART_Transmit(&huart2, stop_cmd, 4, 100);
      }
      else if(bufferfromRQ == 'B') 
      {
          is_safe_to_move = 0;
          
          // TURN ACTIVE BUZZER ON!
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET); 

          HAL_UART_Transmit(&huart2, move_backward_cmd, 4, 100);
          osDelay(900); 

          HAL_UART_Transmit(&huart2, (uint8_t[]){0xCA, 0x00}, 2, 100);
          HAL_UART_Transmit(&huart2, (uint8_t[]){0xC2, 0x30}, 2, 100); // for the turning 
          osDelay(1400); // for the turning

          HAL_UART_Transmit(&huart2, move_forward_cmd, 4, 100);

          uint8_t discard;
          while(xQueueReceive(myQueue01Handle, &discard, 0) == pdPASS);

          is_parking = 1; 
          is_safe_to_move = 1;
      }
    }
    osDelay(1);
  }
}

/* USER CODE BEGIN Header_StartTask03 */
void StartTask03(void *argument)
{
  for(;;)
  {
    xSemaphoreTake(myBinarySem01Handle, portMAX_DELAY);
    buffertoRQ = rxdata;
    
    if(xQueueSend(myQueue01Handle, &buffertoRQ, portMAX_DELAY) != pdPASS) {
      HAL_UART_Transmit_IT(&huart1, &error, 1);
    }

    HAL_UART_Receive_IT(&huart1, &rxdata, 1);
  }
}

/* USER CODE BEGIN Header_StartTask04 */
void StartTask04(void *argument)
{
  osDelay(200); 

  for(;;)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET);

    uint32_t timeout = 0;
    while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET && timeout < 10000) { timeout++; delay_us(1); }

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_SET && __HAL_TIM_GET_COUNTER(&htim2) < 25000);

    local_time = __HAL_TIM_GET_COUNTER(&htim2);
    distance_front_cm = local_time * .034 / 2;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

    timeout = 0;
    while(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_RESET && timeout < 10000) { timeout++; delay_us(1); }

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET && __HAL_TIM_GET_COUNTER(&htim2) < 25000);

    local_time = __HAL_TIM_GET_COUNTER(&htim2);
    distance_right_cm = local_time * .034 / 2;

    if (is_parking == 1 && distance_front_cm > 0 && distance_front_cm <= 20) 
    {
        is_parking = 0; 
        
        // Inject the Stop command to the absolute front of the queue
        // (The motor task receives this 'S' and will turn the buzzer OFF)
        uint8_t stop_signal = 'S';
        xQueueSendToFront(myQueue01Handle, &stop_signal, 0);
    }

    if(robot_active == 1 && is_parking == 0) 
    {
        if(distance_right_cm > 60)
        {
            if(in_gap_tracking == 0)
            {
                in_gap_tracking = 1;
                gap_start_time = HAL_GetTick(); 
            }
            else
            {
                if(first_turn_triggered == 0 && (HAL_GetTick() - gap_start_time) >= 500)
                {
                    if(is_safe_to_move == 1)
                    {
                        is_safe_to_move = 0;
                        first_turn_triggered = 1; 
                        
                        uint8_t turn_signal = 'B';
                        xQueueSendToFront(myQueue01Handle, &turn_signal, 0);
                    }
                }
            }
        }
        else
        {
            in_gap_tracking = 0;
        }
    }
    else
    {
        in_gap_tracking = 0;
    }

    osDelay(50);
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1) {
    HAL_IncTick();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
