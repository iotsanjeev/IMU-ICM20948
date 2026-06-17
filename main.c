/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : This file contains the code for the ICM20948 sensor interfacing with the STM32F4 microcontroller using I2C communication protocol.
  * The code reads the accelerometer and gyroscope data from the ICM20948 sensor (at I2C1 and I2C2) and estimates the roll and pitch angles using sensor fusion.
  * The code also prints the roll and pitch angles via USART3.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#include "ICM20948.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
double thetaHat_acc_rad; // Estimated pitch angle (theta)
double phiHat_acc_rad;   // Estimated roll angle (phi)
double P;                // Roll rate, after sensor fusion for IMU at I2C1
double Q;                // Pitch rate, after sensor fusion for IMU at I2C1
double P1;               // roll rate after sensor fusion for IMU at I2C2
double Q1;               // pitch rate after  sensor fusion for IMU at I2C2
double Ax;               // Acceleration along the x-axis, typically from the accelerometer
double Ay;               // Acceleration along the y-axis, typically from the accelerometer
double Az;               // Acceleration along the z-axis, typically from the accelerometer
double Gx;               // Gyroscope measurement of angular velocity around the x-axis
double Gy;               // Gyroscope measurement of angular velocity around the y-axis
double Gz;               // Gyroscope measurement of angular velocity around the z-axis


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
/*This function overrides the _write system call to route standard output (i.e. printf) through UART3 , allowing for serial communication.*/
int _write(int fd,char*ptr,int len) //
	  	{
	  		HAL_UART_Transmit(&huart3,(uint8_t*)ptr,len,HAL_MAX_DELAY);
	  		return len;
	  	}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void userbank_select(uint8_t ub,uint8_t I2C_Dev_Address); //Function to select the user bank to access specify icm20948 register
void icm20948_read(userbank ub,uint8_t I2C_Dev_Address,uint8_t reg,uint8_t *data); //Function to read specific icm20948 register values and print using USART on serial monitor
void icm20948_write(userbank ub,uint8_t I2C_Dev_Address,uint8_t reg,uint8_t data); //Function to write specific icm20948 register values and print using USART on serial monitor
void icm20948_init(uint8_t I2C_Dev_Address); //Function to initialize the icm20948 sensor
void icm20948_accel_data_1(icm_20948_data * data,uint8_t I2C_Dev_Address); //Function to read data from the accelerometer
void icm20948_gyro_data_1(icm_20948_data * data,uint8_t I2C_Dev_Address); //Function to read data from the gyroscope

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	icm_20948_data accel_data; // Structure to store the accelerometer data
	icm_20948_data gyro_data; // Structure to store the gyroscope data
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
  MX_USART3_UART_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  icm20948_init(0x68<<1); // Initialize the icm20948 sensor connected to I2C1
  icm20948_init(0x69<<1); // Initialize the icm20948 sensor connected to I2C2
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  icm20948_accel_data_1(&accel_data,0x68<<1); // Read the accelerometer data from the icm20948 sensor connected to I2C1
	  icm20948_gyro_data_1(&gyro_data,0x68<<1); // Read the gyroscope data from the icm20948 sensor connected to I2C1
	  icm20948_accel_data_1(&accel_data,0x69<<1); // Read the accelerometer data from the icm20948 sensor connected to I2C2
	  icm20948_gyro_data_1(&gyro_data,0x69<<1); // Read the gyroscope data from the icm20948 sensor connected to I2C2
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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
  hi2c1.Init.Timing = 0x2010091A;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hi2c2.Init.Timing = 0x2010091A;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_EVEN;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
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
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//Function to select the user bank to access specify icm20948 register
void userbank_select(uint8_t ub, uint8_t I2C_Dev_Address)
{
	uint8_t reg = 0x7f;//USER_BANK_SELECT_REGISTER ADDRESS
	uint8_t user_bank = ub;//SELECTING USER BANK 0
	HAL_I2C_Mem_Write(ICM20948_I2C,I2C_Dev_Address,reg,1,&user_bank,1, 100); //WRITE USER BANK SELECT REGISTER (Note: HAL_I2C_Mem_Write is used to write data to a specific register of the I2C device)
}

//Function to read specific icm20948 register values and print using USART on serial monitor
void icm20948_read(userbank ub,uint8_t I2C_Dev_Address, uint8_t reg, uint8_t * data)
{
	userbank_select(ub,I2C_Dev_Address); //Select the user bank
	reg = READ |reg; //Set the read bit
	uint8_t reg_val; //Variable to store the register value
		HAL_I2C_Mem_Read(ICM20948_I2C,I2C_Dev_Address,reg,1,&reg_val,1, 100); //Read the register value
	*data = reg_val; //Store the register value in the data pointer
	//printf("Address:0x%x Register value: 0x%x \n\r",reg,reg_val); //Print the register value via USART3
}


void icm20948_write(userbank ub,uint8_t I2C_Dev_Address,uint8_t reg,uint8_t reg_val)
{
	userbank_select(ub,I2C_Dev_Address); //Select the user bank
	reg = WRITE |reg; //Set the write bit
	HAL_I2C_Mem_Write(ICM20948_I2C,I2C_Dev_Address,reg,1,&reg_val,1, 100); //Write the register value
	//printf("Address:0x%x Register value: 0x%x \n\r\r",reg,reg_val); //Print the register value via USART3

}
void icm20948_init(uint8_t I2C_Dev_Address)
{
	//uint8_t temp_data;
	icm20948_write(ub_0,I2C_Dev_Address,B0_PWR_MGMT_1,0xc1); //Reset the icm20948 sensor
	icm20948_write(ub_0,I2C_Dev_Address,B0_PWR_MGMT_1,0x01); //Set the clock source to Auto select and disable sleep mode (i.e. wake up the sensor)
	icm20948_write(ub_0,I2C_Dev_Address,B0_LP_CONFIG,0x30); //Set the low power mode configuration
	icm20948_write(ub_0,I2C_Dev_Address,B0_PWR_MGMT_2,0x00); //Enable all sensors (i.e. accelerometer, gyroscope and magnetometer)
	icm20948_write(ub_2,I2C_Dev_Address,B2_ODR_ALIGN_EN,0x01); //Enable ODR alignment

	icm20948_write(ub_2,I2C_Dev_Address,B2_GYRO_SMPLRT_DIV,0x00); //Set the gyroscope sample rate

	icm20948_write(ub_2,I2C_Dev_Address,B2_GYRO_CONFIG_1,_250dps|0x01); //Set the gyroscope configuration
	icm20948_write(ub_2,I2C_Dev_Address,B2_GYRO_CONFIG_2,0x00); //Set the gyroscope configuration
	icm20948_write(ub_2,I2C_Dev_Address,B2_ACCEL_SMPLRT_DIV_1,0x00); //Set the accelerometer sample rate
	icm20948_write(ub_2,I2C_Dev_Address,B2_ACCEL_SMPLRT_DIV_2,0x00); //Set the accelerometer sample rate

	icm20948_write(ub_2,I2C_Dev_Address,B2_ACCEL_CONFIG_1,_2g|0x01); //Set the accelerometer configuration (i.e. range +-2g)

	//icm20948_read(ub_0,B0_USER_CTRL,&temp_data);
	//temp_data |=0x10;
	icm20948_write(ub_0,I2C_Dev_Address,B0_USER_CTRL,0x00); //Enable I2C Master mode
	//icm20948_read(ub_0,B0_PWR_MGMT_1,&temp_data);
	//printf("%x",temp_data);
	//userbank_select(ub_0);

}

void icm20948_accel_data_1(icm_20948_data * data,uint8_t I2C_Dev_Address)  //function to read data from the accelerometer

{
//	I2C_Dev_Address==0x68<<1;
	uint8_t data_accel_rx[6];//define an array to store high and low bytes from accelerometer
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_XOUT_H,&data_accel_rx[0]); //Read high byte of accelerometer from X axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_YOUT_H,&data_accel_rx[2]); //Read high byte of accelerometer from Y axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_ZOUT_H,&data_accel_rx[4]); //Read high byte of accelerometer from Z axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_XOUT_L,&data_accel_rx[1]); //Read Low byte of accelerometer from X axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_YOUT_L,&data_accel_rx[3]); //Read Low byte of accelerometer from Y axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_ACCEL_ZOUT_L,&data_accel_rx[5]); //Read Low byte of accelerometer from Z axis
	data->x_accel = (int16_t)((data_accel_rx[0]<<8)|(data_accel_rx[1]));//combine the 2 byte data acquired from accelerometer at X axis
	data->y_accel = (int16_t)((data_accel_rx[2]<<8)|(data_accel_rx[3]));//combine the 2 byte data acquired from accelerometer at Y axis
	data->z_accel = (int16_t)((data_accel_rx[4]<<8)|(data_accel_rx[5]));//combine the 2 byte data acquired from accelerometer at Z axis

	//convert the RAW DATA value to m/s^2 in terms of g
	data->x_accel = (data->x_accel/65536)*4.0*9.8; //convert the RAW DATA value to m/s^2 in terms of g in x axis
	data->y_accel = (data->y_accel/65536)*4.0*9.8; //convert the RAW DATA value to m/s^2 in terms of g in y axis
	data->z_accel = (data->z_accel/65536)*4.0*9.8; //convert the RAW DATA value to m/s^2 in terms of g in z axis

	//print acceleration in 3-axis
	//printf("Accelerometer : %.2f  %.2f 	%.2f \n\r",data->x_accel,data->y_accel,data->z_accel);

	//estimate angles using accelerometer measurements
	 phiHat_acc_rad = atanf(data->y_accel / data->z_accel)*(180/3.14); //Roll angle (supposed to be in radians but converted to degrees)
	 thetaHat_acc_rad = asinf(data->x_accel )*(180/3.14); //Pitch angle (supposed to be in radians but converted to degrees)
	 Ax = data->x_accel*(-1); //convert the acceleration in x axis to positive value
	 Ay = data-> y_accel *(-1); //convert the acceleration in y axis to positive value
	 Az = data->z_accel*(-1); //convert the acceleration in z axis to positive value


	//print the values of roll and pitch angles via USART3

// printf("Ax:%.2f\tAy%.2f\tAz%.2f\t|",Ax,Ay,Az);
}

void icm20948_gyro_data_1(icm_20948_data * data, uint8_t I2C_Dev_Address)

{
//	I2C_Dev_Address==0X68<<1;
	uint8_t data_gyro_rx[6];
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_XOUT_H,&data_gyro_rx[0]); //Read high byte of gyroscope from X axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_YOUT_H,&data_gyro_rx[2]); //Read high byte of gyroscope from Y axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_ZOUT_H,&data_gyro_rx[4]); //Read high byte of gyroscope from Z axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_XOUT_L,&data_gyro_rx[1]); //Read low byte of gyroscope from X axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_YOUT_L,&data_gyro_rx[3]); //Read low byte of gyroscope from Y axis
	icm20948_read(ub_0,I2C_Dev_Address,B0_GYRO_ZOUT_L,&data_gyro_rx[5]); //Read low byte of gyroscope from Z axis
	data->x_gyro = (int16_t)((data_gyro_rx[0]<<8)|(data_gyro_rx[1])); //combine the 2 byte data acquired from gyroscope at X axis
	data->y_gyro = (int16_t)((data_gyro_rx[2]<<8)|(data_gyro_rx[3])); //combine the 2 byte data acquired from gyroscope at Y axis
	data->z_gyro = (int16_t)((data_gyro_rx[4]<<8)|(data_gyro_rx[5])); //combine the 2 byte data acquired from gyroscope at Z axis
	data->x_gyro = ((data->x_gyro)/131)*0.01744444f; //convert the RAW DATA value to rad/s
	data->y_gyro = ((data->y_gyro)/131)*0.01744444f; //convert the RAW DATA value to rad/s
	data->z_gyro = ((data->z_gyro)/131)*0.01744444f; //convert the RAW DATA value to rad/s

	//transform body rates to euler rates
	double phiHat_rad = 0.0f; // Estimated roll angle (phi) using accelerometer
	double thetaHat_rad = 0.0f; // Estimated pitch angle (theta) using accelerometer
	double a=0.0f,b=0.0f; // Variables to store the sum of 100 samples of the roll and pitch angles
	double phiDot_rps = data->x_gyro + tanf(thetaHat_rad) * (sinf(phiHat_rad) * data->y_gyro + cosf(phiHat_rad) * data->z_gyro); // Angular velocity around the x-axis (roll rate),  from the gyroscope
	double thetaDot_rps = cosf(phiHat_rad) * data->y_gyro - sinf(phiHat_rad) * data->z_gyro; // Angular velocity around the y-axis (pitch rate),  from the gyroscope

	//combine accelerometer estimates with integral of gyro readings
	for(int i=0;i<100;i++)
	{
	phiHat_rad = COMP_FILT_ALPHA * phiHat_acc_rad + (1.0f - COMP_FILT_ALPHA) * (phiHat_rad + (SAMPLE_TIME_MS_USB / 1000.0f) * phiDot_rps); // Filtered or adjusted roll angle (phi) after processing or sensor fusion

	thetaHat_rad = COMP_FILT_ALPHA * thetaHat_acc_rad + (1.0f - COMP_FILT_ALPHA) * (thetaHat_rad + (SAMPLE_TIME_MS_USB / 1000.0f) * thetaDot_rps); // Filtered or adjusted pitch angle (theta) after processing or sensor fusion
	a=a+phiHat_rad; // Sum of 100 samples of the roll angle
	b=b+thetaHat_rad; // Sum of 100 samples of the pitch angle
	}

	 P = (a/100); // Angular velocity around the x-axis (roll rate), from the sensor fusion
	 Q = (b/100); // Angular velocity around the y-axis (pitch rate), from the sensor fusion
	 uint8_t ADD=I2C_Dev_Address; // Variable to store the I2C device address
	 if(ADD==0x69<<1) // Check if the I2C device address is 0x69
	 {
		 printf("Roll_1:%.2f\tPitch_1:%.2f\r\n",P,Q); // Print the roll and pitch angles via USART3
		 HAL_Delay(100);
	 }
	 if(ADD==0x68<<1) // Check if the I2C device address is 0x68
	 {
	 	printf("Roll_2:%.2f\tPitch_2:%.2f\r\n",P,Q); // Print the roll and pitch angles via USART3
	 	HAL_Delay(100);
	 }

	// printf("Gx:%.2f\tGy%.2f\tGz%.2f\r\n",data->x_gyro,data->y_gyro,data->z_gyro);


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
