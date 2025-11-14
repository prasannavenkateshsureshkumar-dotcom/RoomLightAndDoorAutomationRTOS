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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include <stdio.h>      // for sprintf()
#include <stdbool.h>    // for bool, true, false
#include <string.h>     // for strcpy()
#include "FreeRTOS.h"
#include "semphr.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Pin definitions */
#define TOUCH_PIN       GPIO_PIN_3     // PA3
#define TOUCH_PORT      GPIOA

#define IR_PIN          GPIO_PIN_1     // PB1
#define IR_PORT         GPIOB

#define LED1_PIN        GPIO_PIN_11    // PD11
#define LED2_PIN        GPIO_PIN_13    // PD13
#define LED_PORT        GPIOD

#define US_TRIG_PIN     GPIO_PIN_6     // PA6
#define US_TRIG_PORT    GPIOA

#define US_ECHO_PORT    GPIOA
#define US_ECHO_PIN		GPIO_PIN_7

#define SERVO_PWM       TIM_CHANNEL_1  // TIM4_CH1 @ PD12

#define DARK_THRESHOLD  2000           // Adjust after testing

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

// Binary semaphore created globally
osSemaphoreId_t touchSemHandle;
osMessageQueueId_t qServoHandle;
osMessageQueueId_t qLightHandle;
osMessageQueueId_t qDisplayHandle;

volatile uint32_t distance;
volatile uint32_t prevDistance;
volatile uint8_t movement;
volatile uint8_t prevMovement;

typedef enum
{
   CLOSED = 0,
   OPEN
}DoorState_t;

DoorState_t doorState;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void Servo_SetAngle(uint8_t angle);
void TurnOnLight();
void ReadTouchSensor();
void IsMovementDetected();
void GetDistance();
void InfraRed();
void ToggleDoor();
void OLED_ShowMessage(const char * msg);


uint32_t Read_Ultrasonic(void);
uint32_t Read_LDR(void);
void TouchTask(void *argument);
void MotionTask(void *argument);
void LightTask(void *argument);
void ServoTask(void *argument);
void DisplayTask(void *argument);
void MX_FREERTOS_Init(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// ===== DWT Delay Init =====
void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void DWT_Delay_us(uint32_t us)
{
    uint32_t clk_cycle_start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - clk_cycle_start) < cycles);
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    static uint32_t lastTick = 0;
    uint32_t now = HAL_GetTick();

    if (GPIO_Pin == TOUCH_PIN)
    {
        if ((now - lastTick) > 200) // 200ms debounce
        {
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            xSemaphoreGiveFromISR(touchSemHandle, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
        lastTick = now;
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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1500); // Servo mid position
  ssd1306_Init();



  // HAL_Init(), SystemClock_Config(), GPIO/ADC/I2C init done here

  DWT_Init();
  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();

  /* USER CODE END 2 */

  /* Init scheduler */
//  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
//  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
//  osKernelStart();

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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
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
  hi2c1.Init.ClockSpeed = 100000;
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
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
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
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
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
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LED_2_Pin|LED___Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : TOUCH_SENSOR_Pin */
  GPIO_InitStruct.Pin = TOUCH_SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(TOUCH_SENSOR_GPIO_Port, &GPIO_InitStruct);

  /* Enable NVIC interrupt for EXTI Line 3 */
  HAL_NVIC_SetPriority(EXTI3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

  /*Configure GPIO pin : US_TRIG_Pin */
  GPIO_InitStruct.Pin = US_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(US_TRIG_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : INFRA_RED_Pin */
  GPIO_InitStruct.Pin = INFRA_RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(INFRA_RED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_2_Pin LED___Pin */
  GPIO_InitStruct.Pin = LED_2_Pin|LED___Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Function to set servo angle (0 to 180) */
void Servo_SetAngle(uint8_t angle)
{
  uint16_t min_pulse = 500;   // 1ms (for 20ms period = 1000 steps)
  uint16_t max_pulse = 2500;  // 2ms
  uint16_t value = min_pulse + ((max_pulse - min_pulse) * angle) / 180;
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, value);
}

/* ServoTask:
   - Receive commands OPEN/CLOSE
   - Drive servo by setting PWM duty cycle
*//*
void ServoTask(void *argument)
{
    servo_cmd_t cmd;
    char disp[32];

    // Start PWM output
    HAL_TIM_PWM_Start(&SERVO_TIM, SERVO_TIM_CHANNEL);

    for (;;)
    {
        if (osMessageQueueGet(qServoHandle, &cmd, NULL, osWaitForever) == osOK)
        {
            if (cmd == CMD_SERVO_OPEN)
            {
                Servo_SetAngle(90); // open
                strcpy(disp, "Servo: OPEN");
            }
            else
            {
                Servo_SetAngle(0);  // close
                strcpy(disp, "Servo: CLOSED");
            }
            osMessageQueuePut(qDisplayHandle, disp, 0, 0);
        }
    }
}

//
void DisplayTask()
{
    char msg[32];
    OLED_ShowMessage("System Ready");

    for (;;)
    {
        if (osMessageQueueGet(qDisplayHandle, &msg, NULL, osWaitForever) == osOK)
        {
            OLED_ShowMessage(msg);
        }
    }

}*/

void OLED_ShowMessage(const char *txt)
{
    char buf[32];          // ← temporary modifiable buffer
    strcpy(buf, txt);      // copy const → char*

    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 0);
    ssd1306_WriteString(buf, Font_11x18, White);
    ssd1306_UpdateScreen();
}


uint32_t Read_Ultrasonic(void)
{
    uint32_t echoTime = 0;
    uint32_t timeout = 30000;  // safety timeout (~30ms)

    // Trigger 10us pulse
    HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_SET);
    DWT_Delay_us(10);
    HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_RESET);

    // Make sure timer is started
    HAL_TIM_Base_Start(&htim3);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    // Wait for rising edge or timeout
    while (!HAL_GPIO_ReadPin(US_ECHO_PORT, US_ECHO_PIN) && __HAL_TIM_GET_COUNTER(&htim3) < timeout);

    // Rising edge detected
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    // Wait for falling edge or timeout
    while (HAL_GPIO_ReadPin(US_ECHO_PORT, US_ECHO_PIN) && __HAL_TIM_GET_COUNTER(&htim3) < timeout);

    echoTime = __HAL_TIM_GET_COUNTER(&htim3);

    HAL_TIM_Base_Stop(&htim3);

    // Convert timer counts to microseconds (timer freq = 1MHz)
    // TIM3 prescaler = 83 → 1MHz counter for 84MHz clock
    float distance_cm = (echoTime * 0.034f) / 2.0f;

    return (uint32_t)distance_cm;
}


uint32_t Read_LDR(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    return HAL_ADC_GetValue(&hadc1);
}

void TouchTask(void *argument)
{
    bool doorOpen = false;
    char msg[32];

    for (;;)
    {
        if (xSemaphoreTake(touchSemHandle, portMAX_DELAY) == pdTRUE)
        {
            doorOpen = !doorOpen;
            uint8_t cmd = doorOpen ? 1 : 0;
            osMessageQueuePut(qServoHandle, &cmd, 0, 0);
            sprintf(msg, doorOpen ? "Door Opened" : "Door Closed");
            osMessageQueuePut(qDisplayHandle, msg, 0, 0);
        }
        osDelay(59);
    }
}


void MotionTask(void *argument)
{
    uint8_t motion;
    for (;;)
    {
        int ir = HAL_GPIO_ReadPin(IR_PORT, IR_PIN);
        uint32_t dist = Read_Ultrasonic();

        motion = (ir == 0 || (dist > 0 && dist < 50U)) ? 1 : 0;
        osMessageQueuePut(qLightHandle, &motion, 0, 0);

        osDelay(300);
    }
}

void LightTask(void *argument)
{
    uint8_t motion;
    char msg[32];
    for (;;)
    {
        if (osMessageQueueGet(qLightHandle, &motion, NULL, osWaitForever) == osOK)
        {
            uint32_t ldrVal = Read_LDR();
            bool dark = (ldrVal < DARK_THRESHOLD);

            if (motion && dark)
            {
                HAL_GPIO_WritePin(LED_PORT, LED1_PIN, GPIO_PIN_SET);
                HAL_GPIO_WritePin(LED_PORT, LED2_PIN, GPIO_PIN_SET);
                strcpy(msg, "Lights ON");
            }
            else
            {
                HAL_GPIO_WritePin(LED_PORT, LED1_PIN, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(LED_PORT, LED2_PIN, GPIO_PIN_RESET);
                strcpy(msg, "Lights OFF");
            }
            osMessageQueuePut(qDisplayHandle, msg, 0, 0);
        }
        osDelay(10);
    }
}



void ServoTask(void *argument)
{
    uint8_t cmd;
    char msg[32];
    for (;;)
    {
        if (osMessageQueueGet(qServoHandle, &cmd, NULL, osWaitForever) == osOK)
        {
            if (cmd == 1)
            {
                Servo_SetAngle(90);
                strcpy(msg, "DOOR OPEN");
            }
            else
            {
                Servo_SetAngle(0);
                strcpy(msg, "DOOR CLOSE");
            }
            osMessageQueuePut(qDisplayHandle, msg, 0, 0);
        }
        osDelay(50);
    }
}

void DisplayTask(void *argument)
{
    char msg[32];
    OLED_ShowMessage("System Ready");
    osDelay(1000);

    for (;;)
    {
        if (osMessageQueueGet(qDisplayHandle, &msg, NULL, osWaitForever) == osOK)
        {
            OLED_ShowMessage(msg);
        }
        osDelay(1000);
    }
}


void MX_FREERTOS_Init(void)
{
    // Touch semaphore
	touchSemHandle = xSemaphoreCreateBinary();

    // Queues
    qServoHandle = osMessageQueueNew(10, sizeof(uint8_t), NULL);
    qLightHandle = osMessageQueueNew(10, sizeof(uint8_t), NULL);
    qDisplayHandle = osMessageQueueNew(20, 32, NULL);

    // Task attributes
    const osThreadAttr_t touchTask_attributes = {
        .name = "touchTask",
        .priority = osPriorityNormal,
        .stack_size = 512*2
    };

    const osThreadAttr_t motionTask_attributes = {
        .name = "motionTask",
        .priority = osPriorityNormal,
        .stack_size = 512*2
    };

    const osThreadAttr_t lightTask_attributes = {
        .name = "lightTask",
        .priority = osPriorityNormal,
        .stack_size = 512*2
    };

    const osThreadAttr_t servoTask_attributes = {
        .name = "servoTask",
        .priority = osPriorityAboveNormal,
        .stack_size = 512*2
    };

    const osThreadAttr_t displayTask_attributes = {
        .name = "displayTask",
        .priority = osPriorityAboveNormal,
        .stack_size = 1024*2
    };

    // Tasks creation
//    osThreadNew(TouchTask, NULL, &touchTask_attributes);
    osThreadNew(MotionTask, NULL, &motionTask_attributes);
    osThreadNew(LightTask, NULL, &lightTask_attributes);
    osThreadNew(ServoTask, NULL, &servoTask_attributes);
    osThreadNew(DisplayTask, NULL, &displayTask_attributes);

    osThreadId_t t = osThreadNew(TouchTask, NULL, &touchTask_attributes);
    if (t == NULL) {
        Error_Handler();   // This will trigger immediately
    }
}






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
