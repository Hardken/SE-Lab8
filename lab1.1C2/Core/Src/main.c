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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc_custom.h"
#include "usbd_cdc_if.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PULSOSVUELTA 2768       // Pulsos por vuelta del encoder
#define D 			 33.4f     // Diámetro de la rueda (mm)
#define MAX_VEL 	 262.323f  // Velocidad máxima (mm/s)
#define ADC_MAX      4095.0f    // Valor máximo de ADC de 12 bits
#define VREF         3.3f       // Voltaje de referencia ADC
#define NUM_PINES 	 4         // Número de pines/sensores utilizados
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

/* USER CODE BEGIN PV */
extern volatile float velocidad; // Variable global para la velocidad
uint16_t pinesPB[NUM_PINES] = {GPIO_PIN_0, GPIO_PIN_1, GPIO_PIN_2, GPIO_PIN_3}; // Pines de los sensores
const uint32_t adc_pins[NUM_PINES] = {ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5}; // Canales ADC de los sensores

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
// Configura el ciclo de trabajo del PWM en el canal especificado
volatile void PWM_SetDuty(TIM_HandleTypeDef *htim, uint32_t channel, float duty_percent);

// Calcula el ciclo de trabajo PWM basado en la velocidad deseada
float dutyCycle(float v);

// Convierte el promedio ADC a voltaje
float adc_to_volt(float adc_avg);

// Funciones para convertir el valor ADC a distancia (mm) para cada sensor
float adc_to_mm_1(float adc);
float adc_to_mm_2(float adc);
float adc_to_mm_3(float adc);
float adc_to_mm_4(float adc);

// Calcula el ciclo de trabajo PWM según voltaje y velocidad angular
float pwm_motor(float voltaje, float velAngular);

// Lee el valor ADC del sensor "apagado"
uint32_t adc_sensores_off(int i);

// Lee el valor ADC del sensor "encendido"
uint32_t adc_sensores_on(int i);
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
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); // Inicia el contador del encoder (medición de pulsos de giro)
  HAL_TIM_Base_Start(&htim2);                     // Inicia el timer usado para tomar el tiempo de medición
  HAL_TIM_Base_Start(&htim5);                     // Timer para comparación de tiempo entre muestras
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);       // Inicia el PWM para controlar el motor
  ADC_Init_Custom(&hadc1);                        // Inicializa el ADC personalizado

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13,0);        // Enciende el LED PC13 como indicador
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  char buffer[128];         // Buffer para los datos enviados por USB
  char dir = 'n';           // Dirección del giro (n: neutro, l: izquierda, r: derecha)

  int16_t pulsos = 0;       // Pulsos del encoder

  uint32_t adc_vol = 0;     // Valor de voltaje medido por ADC
  uint32_t ahora = 0;       // Tiempo actual (cuenta de TIM5)
  uint32_t prev = 0;        // Tiempo anterior para transmisión
  uint32_t prev1 = 0;       // Tiempo anterior para reset de RPM
  uint32_t sum_off[NUM_PINES] = {0}; // Suma de lecturas ADC en modo off
  uint32_t sum_on[NUM_PINES]  = {0}; // Suma de lecturas ADC en modo on

  float adc_off[NUM_PINES] = {0};      // Promedio ADC modo off
  float adc_on[NUM_PINES]  = {0};      // Promedio ADC modo on
  float adc_enviar[NUM_PINES] = {0};   // Valor promedio final a enviar
  float tiempo = 0;                    // Tiempo entre mediciones
  float rpm = 0;                       // Revoluciones por minuto
  float vAngular = 0;                  // Velocidad angular (rad/s)
  float velineal = 0;                  // Velocidad lineal (mm/s)
  float duty = 0;                      // Ciclo de trabajo PWM calculado
  float voltaje_motor = 0;             // Voltaje del motor (opcional)
  float dist1 = 0;                     // Distancia sensor 1 (mm)
  float dist2 = 0;                     // Distancia sensor 2 (mm)
  float dist3 = 0;                     // Distancia sensor 3 (mm)
  float dist4 = 0;                     // Distancia sensor 4 (mm)

  while (1)
  {
	  /*
	  // Lectura y promedio de sensores
	  for (int var = 0; var < NUM_PINES; var++) {
		  sum_off[var] = 0;
		  sum_on[var]  = 0;
		  adc_off[var] = 0;
		  adc_on[var]  = 0;
	  }
	  for (int var = 0; var < 10; var++) {
		  for (int var1 = 0; var1 < NUM_PINES; var1++) {
			  sum_off[var1] += adc_sensores_off(var1);
			  sum_on[var1]  += adc_sensores_on(var1);
		  }
	  }
	  for (int var1 = 0; var1 < NUM_PINES; var1++) {
		  adc_off[var1] = (float)sum_off[var1] / 10.0f;
		  adc_on[var1]  = (float)sum_on[var1]  / 10.0f;
		  adc_enviar[var1] = (adc_off[var1]+adc_on[var1])/2;
	  }
	  dist1 = adc_to_mm_1(adc_enviar[0]);
	  dist2 = adc_to_mm_2(adc_enviar[1]);
	  dist3 = adc_to_mm_3(adc_enviar[2]);
	  dist4 = adc_to_mm_4(adc_enviar[3]);
	  adc_vol = ADC_SelectCH(&hadc1, ADC_CHANNEL_7);
	  */
	  //voltaje_motor = adc_to_volt(adc_vol);   // Convierte el valor ADC a voltaje real del motor
	  //duty = pwm_motor(voltaje_motor, vAngular); // Calcula el duty según voltaje y velocidad angular

	  duty = dutyCycle(velocidad); // Calcula el ciclo de trabajo PWM según la velocidad deseada
	  PWM_SetDuty(&htim3, TIM_CHANNEL_1, duty); // Aplica el ciclo de trabajo al PWM del motor

	  ahora  = TIM5->CNT;        // Lee el tiempo actual del timer 5
	  pulsos = TIM4->CNT;        // Lee el contador de pulsos del encoder
	  tiempo = TIM2->CNT / 1000000.0f; // Calcula el tiempo en segundos (timer 2)

	  // Determina la dirección del giro según los pulsos del encoder
	  if (pulsos < 0) { pulsos = -pulsos; dir = 'l'; }
	  else if (pulsos > 0) { dir = 'r'; }
	  else { dir = 'n'; }

	  // Si se alcanzan suficientes pulsos y hay tiempo medido, calcula RPM y velocidades
	  if (pulsos >= PULSOSVUELTA/256 && tiempo > 0.0f) {
		  rpm      = ((float)pulsos / (float)PULSOSVUELTA) * (60.0f / tiempo); // Calcula RPM
		  vAngular = (2.0f * 3.1415926f * rpm) / 60.0f;                       // Velocidad angular
		  velineal = vAngular * (D / 2.0f);                                   // Velocidad lineal
		  prev1    = ahora;                                                   // Guarda el tiempo actual
		  TIM2->CNT = 0;                                                      // Resetea timer de tiempo
		  TIM4->CNT = 0;                                                      // Resetea contador de pulsos
		  if (rpm < 10.0f) { rpm = 0.0f; dir = 'n'; }                         // Si RPM muy baja, pone neutro
	  }

	  // Transmite los datos por USB CDC cada 50ms aprox
	  if (ahora - prev >= 50000) {
		  // Formato de envío: RPM, dirección y velocidad lineal
		  snprintf(buffer, sizeof(buffer),
		           "RPM:%.1f;DIR:%c;VEL:%.1f\n",
		           rpm, dir, velineal);
		  CDC_Transmit_FS((uint8_t*)buffer, strlen(buffer)); // Envía por USB
		  prev = ahora;                                      // Actualiza tiempo anterior
	  }

	  // Si pasa mucho tiempo sin pulsos, pone todo en cero
	  if ((ahora - prev1) >= 50000) {
		  rpm = 0.0f;
		  vAngular = 0.0f;
		  velineal = 0.0f;
		  TIM2->CNT = 0;
		  TIM4->CNT = 0;
		  prev1 = ahora;
		  dir = 'n';
	  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
// Configuración del reloj principal del sistema (velocidades de buses y PLL)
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
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
// Inicializa el ADC1 en modo escaneo, resolución, canales, etc.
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
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = ENABLE;
  hadc1.Init.NbrOfDiscConversion = 1;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 4;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
// Inicializa el timer 2, usado para medir tiempos entre vueltas
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 96-1;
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
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
// Inicializa el timer 3, usado para generar el PWM
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1096-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
// Inicializa el timer 4 en modo encoder para contar pulsos del motor
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_FALLING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_FALLING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 5;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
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
// Inicializa el timer 5 para contar tiempo general
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 95;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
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
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
// Inicializa los pines GPIO (LED, sensores, motores, etc.)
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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, izq_Pin|der_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, sen1_Pin|sen2_Pin|sen3_Pin|sen4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : izq_Pin der_Pin */
  GPIO_InitStruct.Pin = izq_Pin|der_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : sen1_Pin sen2_Pin sen3_Pin sen4_Pin */
  GPIO_InitStruct.Pin = sen1_Pin|sen2_Pin|sen3_Pin|sen4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/*
uint32_t adc_sensores_off(int i){
	HAL_GPIO_WritePin(GPIOB, pinesPB[i], 0);              // Apaga el sensor
	(void)ADC_SelectCH(&hadc1, adc_pins[i]);              // Realiza una conversión dummy
    return ADC_SelectCH(&hadc1, adc_pins[i]);             // Retorna la lectura ADC
}
uint32_t adc_sensores_on(int i){
	HAL_GPIO_WritePin(GPIOB, pinesPB[i], 1);              // Prende el sensor
	(void)ADC_SelectCH(&hadc1, adc_pins[i]);              // Conversión dummy
	uint32_t v = ADC_SelectCH(&hadc1, adc_pins[i]);       // Lectura real
	HAL_GPIO_WritePin(GPIOB, pinesPB[i], 0);              // Apaga el sensor
	return v;
}
*/
// Configura el ciclo de trabajo del PWM (manejo de velocidad del motor)
volatile void PWM_SetDuty(TIM_HandleTypeDef *htim, uint32_t channel, float duty_percent) {
	uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);
 	uint32_t ccr = (uint32_t)((duty_percent / 100.0f) * (arr + 1));
	__HAL_TIM_SET_COMPARE(htim, channel, ccr);
}

// Calcula el ciclo de trabajo PWM necesario según voltaje y velocidad angular
float pwm_motor(float voltaje, float velAngular){
	float k = voltaje/velAngular;
	return (k*velAngular*100)/voltaje;
}

// Calcula el ciclo de trabajo PWM según la velocidad deseada
float dutyCycle(float v){
    return ((100) * v / MAX_VEL);
}

// Convierte el promedio ADC a voltaje real
float adc_to_volt(float adc_avg)
{
    return (adc_avg / ADC_MAX) * VREF;
}
/*
// Convierte el valor ADC a distancia en mm para cada sensor (calibración específica)
float adc_to_mm_1(float adc) {
    const float A = 4250.4f;
    const float B = -0.715f;
    if (!(isfinite(adc)) || adc <= 0.0f) return 0;
    float x_mm = powf(adc / A, 1.0f / B);
    return x_mm / 10.0f; // pasar mm -> cm
}

float adc_to_mm_2(float adc) {
    const float A = 3356.6f;
    const float B = -0.648f;
    if (!(isfinite(adc)) || adc <= 0.0f) return 0;
    float x_mm = powf(adc / A, 1.0f / B);
    return (x_mm*100) / 10.0f;
}

float adc_to_mm_3(float adc) {
    const float A = 2056.3f;
    const float B = -0.854f;
    if (!(isfinite(adc)) || adc <= 0.0f) return 0;
    float x_mm = powf(adc / A, 1.0f / B);
    return (x_mm*100) / 10.0f;
}

float adc_to_mm_4(float adc) {
    const float A = 506.05f;
    const float B = -0.693f;
    if (!(isfinite(adc)) || adc <= 0.0f) return 0;
    float x_mm = powf(adc / A, 1.0f / B);
    return (x_mm*100) / 10.0f;
}
*/
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
// Manejador de error: desactiva las interrupciones y entra en bucle infinito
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
// Imprime el nombre de archivo y línea cuando ocurre un error de parámetro
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
