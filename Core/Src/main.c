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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
	TIM_HandleTypeDef *htim;
	uint32_t channel;
	GPIO_TypeDef *port;
	uint32_t pin;
	uint32_t risingTiming;
	uint32_t fallingTime;
	uint32_t it_cc;
	float distance;

}HCSR04;

typedef struct
{
	float gx, gy, gz;
};

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERV1 TIM_CHANNEL_4
#define SERV2 TIM_CHANNEL_3
#define ECHO2 TIM_CHANNEL_2
#define ECHO1 TIM_CHANNEL_3
#define ECHO3 TIM_CHANNEL_1
#define MA_P TIM_CHANNEL_1
#define MA_N TIM_CHANNEL_2
#define MB_P TIM_CHANNEL_3
#define MB_N TIM_CHANNEL_4
#define MA_P_TIM htim2
#define MA_N_TIM htim2
#define MB_P_TIM htim2
#define MB_N_TIM htim2
#define ECHO1_TIM htim4
#define ECHO2_TIM htim4
#define ECHO3_TIM htim4
#define SERV1_TIM htim1
#define SERV2_TIM htim1
#define MPU6050_ADDR         (0x68 << 1) // endereço I2C (AD0=GND)
#define MPU6050_RA_SMPLRT_DIV     0x19
#define MPU6050_RA_CONFIG         0x1A
#define MPU6050_RA_GYRO_CONFIG    0x1B
#define MPU6050_RA_ACCEL_CONFIG   0x1C
#define MPU6050_RA_ACCEL_XOUT_H   0x3B
#define MPU6050_RA_TEMP_OUT_H     0x41
#define MPU6050_RA_GYRO_XOUT_H    0x43
#define MPU6050_RA_PWR_MGMT_1     0x6B
#define MPU6050_RA_WHO_AM_I       0x75
#define ACC_LSB_2G    16384.0f
#define GYRO_LSB_250  131.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint32_t IC_Val1 = 0;
uint32_t IC_Val2 = 0;
uint32_t Difference = 0;
uint32_t Difference2 = 0;
uint32_t Difference3 = 0;
uint8_t Is_First_Captured = 0;  // is the first value captured ?
uint32_t Distance  = 0;
uint32_t Distance2 = 0;
uint32_t Distance3 = 0;
HCSR04 hcsr04_1 = {&htim4, TIM_CHANNEL_3, TRIG1_GPIO_Port, TRIG1_Pin, 0, 0, TIM_IT_CC3, 0};
HCSR04 hcsr04_2 = {&htim4, TIM_CHANNEL_2, TRIG2_GPIO_Port, TRIG2_Pin, 0, 0, TIM_IT_CC2, 0};
HCSR04 hcsr04_3 = {&htim4, TIM_CHANNEL_1, TRIG3_GPIO_Port, TRIG3_Pin, 0, 0, TIM_IT_CC1, 0};
float ax, ay, az;    // aceleração em g
float gx, gy, gz;    // giroscópio em °/s
float tempC;         // temperatura em °C

void delayus(uint16_t time){
	__HAL_TIM_SET_COUNTER(&htim4,0);
	while(__HAL_TIM_GET_COUNTER (&htim4) < time);
}

// Let's write the callback function
//essa desgraca ignora se quiseruty

void capture_duty(uint8_t Is_first_captured, HCSR04 *handle, TIM_HandleTypeDef *htim)
{
	int32_t difference;
	if (Is_first_captured == 0)
	{
		handle->risingTiming = HAL_TIM_ReadCapturedValue(htim, handle->channel);
		Is_first_captured = 1;
		__HAL_TIM_SET_CAPTUREPOLARITY(htim, handle->channel, TIM_INPUTCHANNELPOLARITY_FALLING);
	}
	else if (Is_first_captured == 1)
	{
		handle->fallingTime = HAL_TIM_ReadCapturedValue(htim, handle->channel);
		__HAL_TIM_SET_COUNTER(htim, 0);

		if (handle->fallingTime > handle->risingTiming)
		{
			difference = handle->fallingTime - handle->risingTiming;
		}
		else if (handle->fallingTime < handle->risingTiming)
		{
			difference = (0xffff - handle->risingTiming) + handle->fallingTime;
		}

		handle->distance = difference * 0.34 / 2;
		Is_first_captured = 0;

		__HAL_TIM_SET_CAPTUREPOLARITY(htim, handle->channel, TIM_INPUTCHANNELPOLARITY_RISING);
	}
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)  // if the interrupt source is channel1
	{
		capture_duty(Is_First_Captured, &hcsr04_1, htim);
		__HAL_TIM_DISABLE_IT(&htim4, TIM_IT_CC1);

	}
	else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)  // if the interrupt source is channel1
	{
		capture_duty(Is_First_Captured, &hcsr04_2, htim);
		__HAL_TIM_DISABLE_IT(&htim4, TIM_IT_CC2);
	}
	else if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)  // if the interrupt source is channel1
	{
		capture_duty(Is_First_Captured, &hcsr04_3, htim);
		__HAL_TIM_DISABLE_IT(&htim4, TIM_IT_CC3);
	}
}

void trig_generetion(HCSR04 *handle)
{
	HAL_GPIO_WritePin(handle->port, handle->pin, GPIO_PIN_SET);
	delayus(10);
	HAL_GPIO_WritePin(handle->port, handle->pin, GPIO_PIN_RESET);
}

void HCSR04_read(HCSR04 *handle)
{
	trig_generetion(handle);
	__HAL_TIM_ENABLE_IT(handle->htim, handle->it_cc);
}

void HCSR04_readAll(HCSR04 *hcsr04_1, HCSR04 *hcsr04_2, HCSR04 *hcsr04_3)
{
	  HCSR04_read(hcsr04_1);
	  HAL_Delay(20);
	  HCSR04_read(hcsr04_2);
	  HAL_Delay(20);
	  HCSR04_read(hcsr04_2);
	  HAL_Delay(20);
}

void movimenta_frente(uint16_t vel_1, uint16_t vel_2)
{
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, vel_1);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, 0);
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, vel_2);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, 0);
}

void movimenta_tras(uint16_t vel_1, uint16_t vel_2)
{
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, 0);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, vel_1);
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, 0);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, vel_2);
}

void parar()
{
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, 0);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, 0);
	__HAL_TIM_SET_COMPARE(&MB_P_TIM, MB_P, 0);
	__HAL_TIM_SET_COMPARE(&MB_N_TIM, MB_N, 0);
}

static void MPU6050_Write(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, HAL_MAX_DELAY);
}

static void MPU6050_Read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, HAL_MAX_DELAY);
}

static int16_t BE16(uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

void MPU6050_Init()
{
	HAL_StatusTypeDef ret;
	uint8_t check;
    MPU6050_Write(MPU6050_RA_PWR_MGMT_1, 0x00); // wake up, clock = gyro X
	 ret = HAL_I2C_Mem_Read(&hi2c2,
							 (0x68 << 1),   // endereço do MPU6050
							 0x75,          // registrador WHO_AM_I
							 I2C_MEMADD_SIZE_8BIT,
							 &check,
							 1,
							 1000);
    HAL_Delay(100);

    //MPU6050_Write(MPU6050_RA_CONFIG, 0x03);      // DLPF=3 (bandwidth ~44Hz accel, 42Hz gyro)
    MPU6050_Write(MPU6050_RA_GYRO_CONFIG, 0x00); // ±250 dps
    MPU6050_Write(MPU6050_RA_ACCEL_CONFIG, 0x00);// ±2 g
    MPU6050_Write(MPU6050_RA_SMPLRT_DIV, 0x00);  // 1 kHz
}

void MPU6050_ReadAll()
{
    uint8_t buf[14];
    MPU6050_Read(MPU6050_RA_GYRO_XOUT_H, buf, 14);

    int16_t raw_gx = BE16(&buf[0]);
    int16_t raw_gy = BE16(&buf[2]);
    int16_t raw_gz = BE16(&buf[4]);
    int16_t raw_temp = BE16(&buf[6]);
//    int16_t raw_gx = BE16(&buf[8]);
//    int16_t raw_gy = BE16(&buf[10]);
//    int16_t raw_gz = BE16(&buf[12]);

//    ax = (float)raw_ax / ACC_LSB_2G;
//    ay = (float)raw_ay / ACC_LSB_2G;
//    az = (float)raw_az / ACC_LSB_2G;

    gx = (float)raw_gx / GYRO_LSB_250;
    gy = (float)raw_gy / GYRO_LSB_250;
    gz = (float)raw_gz / GYRO_LSB_250;

    tempC = (raw_temp / 340.0f) + 36.53f;
}

uint16_t duty;
uint16_t meio;
void aciona_servo(uint8_t valor_ang)
{
	uint16_t valor_porcentagem = valor_ang / 180;
	meio = (500 * valor_porcentagem);
	duty = 500 + meio;
	__HAL_TIM_SET_COMPARE(&SERV1_TIM, SERV1, 500);
	__HAL_TIM_SET_COMPARE(&SERV2_TIM, SERV2, duty);
}

void procura()
{
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, 90);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, 0);
	__HAL_TIM_SET_COMPARE(&MB_P_TIM, MB_P, 0);
	__HAL_TIM_SET_COMPARE(&MB_N_TIM, MB_N, 90);
	HAL_Delay(500);
	__HAL_TIM_SET_COMPARE(&MA_P_TIM, MA_P, 0);
	__HAL_TIM_SET_COMPARE(&MA_N_TIM, MA_N, 90);
	__HAL_TIM_SET_COMPARE(&MB_P_TIM, MB_P, 90);
	__HAL_TIM_SET_COMPARE(&MB_N_TIM, MB_N, 0);
}
//void GPIO_Config_Falling()
//{
////	 GPIO_InitStruct.Pin = GPIO_PIN_4;
//	 GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING; // só borda de descida
//	 GPIO_InitStruct.Pull = GPIO_NOPULL;
//	 HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
//}
//
//void GPIO_Config_Rising()
//{
////	GPIO_InitStruct.Pin = GPIO_PIN_4;
//	GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING; // só borda de descida
//	GPIO_InitStruct.Pull = GPIO_NOPULL;
//	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
//}

void HAL_GPIO_EXTI_Callbeck(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == GPIO_PIN_5)
	{
		if (HAL_GPIO_ReadPin(D2_GPIO_Port, D2_Pin) == GPIO_PIN_SET)
		{
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
//			GPIO_Config_Falling();
		}
		else
		{
			HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
//			GPIO_Config_Rising();
		}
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
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM2_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&SERV1_TIM, SERV1);
  HAL_TIM_PWM_Start(&SERV2_TIM, SERV2);
  HAL_TIM_PWM_Start(&MA_P_TIM, MA_P);
  HAL_TIM_PWM_Start(&MA_N_TIM, MA_N);
  HAL_TIM_PWM_Start(&MB_P_TIM, MB_P);
  HAL_TIM_PWM_Start(&MB_N_TIM, MB_N);
  HAL_TIM_IC_Start_IT(&ECHO1_TIM, ECHO1);
  HAL_TIM_IC_Start_IT(&ECHO2_TIM, ECHO2);
  HAL_TIM_IC_Start_IT(&ECHO3_TIM, ECHO3);
  MPU6050_Init();
  hcsr04_1.channel = TIM_CHANNEL_3;
  hcsr04_1.htim = &htim4;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	movimenta_frente(250, 250);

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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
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
  htim1.Init.Prescaler = 64 - 1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20000 - 1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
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
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 64 - 1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 500 - 1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CNS_GPIO_Port, CNS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CE_Pin|TRIG2_Pin|TRIG1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : CNS_Pin */
  GPIO_InitStruct.Pin = CNS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CNS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CE_Pin TRIG2_Pin TRIG1_Pin */
  GPIO_InitStruct.Pin = CE_Pin|TRIG2_Pin|TRIG1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : TRIG3_Pin */
  GPIO_InitStruct.Pin = TRIG3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(TRIG3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : D2_Pin D1_Pin */
  GPIO_InitStruct.Pin = D2_Pin|D1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
