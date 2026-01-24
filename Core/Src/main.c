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
/*******************************************************************************
  * Credit: [sirojudinMunir]
  * Source: https://github.com/sirojudinMunir/stm32-FOC/blob/master/lib/FOC/FOC_utils.c
  * License: MIT License
  * * Description: foc control ,clarke transform , park transform ,svpwm ,sin_lookuptable ,usb interface ,controller apps
  * Adapted by: [DevJ1n]
  * Date: 2025-12-25
 ******************************************************************************/

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "math.h"
#include "CANSPI.h"
#include <string.h>
#include "controller_app.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

//math
#define TWO_BY_SQRT3 1.15470053838f
#define ONE_BY_SQRT3 0.57735026919f
#define SQRT3_BY_TWO 0.86602540378f
#define SQRT3 1.73205080757f
#define TWO_PI 6.2831853f
#define PI 3.1415926f

// sine lookup table size
#define LUT_SIZE (1024*4)
#define LUT_STEP (TWO_PI / (float)LUT_SIZE)

//motor pole pair
#define POLE_PAIRS 7
#define PWM_PERIOD 1000

//motor torque constant
#define TORQ_CONST 0.0265258

//define encoder
#define AS5600_ADDR 0x36 << 1
#define RAW_ANGLE_REG 0x0C

#define DEG_TO_RAD(deg) ((deg) * 0.017453292519943f)  // π/180
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

//phase current sensor variables
float v_ref = 3.3;
float adc_resolution = 4095.0;
const float gain = 40.0f;
const float shunt = 0.005f;
float sensitivity = (gain*shunt);
float v_offset_phase_a = 1.65;
float v_offset_phase_b = 1.65;
uint16_t adc_a;
uint16_t adc_b;
float current_phase_a = 0;
float current_phase_b = 0;
uint8_t calibration_flag = 0;

//Bus voltage sensor variables
uint16_t adc_vbus;
float VOLT_STEP = 0.01155067f;
float vbus = 0;

//position sensor variables
uint8_t as5600_rx_buf[2];
uint16_t raw_angle;
float degree = 0.0f;
float last_degree = 0.0f;
float delta_degree = 0.0f;
float rpm = 0.0f;
float filtered_rpm = 0.0f;
const float sampling_time = 0.001f;

//CAN variables
uint32_t previous_milliseccond1 = 0;
const uint32_t period_time1 = 100;
uCAN_MSG txMessage;
uCAN_MSG txMessage1;
uCAN_MSG rxMessage;
int can_state = 0;

//control variables
float id = 0.00;
float iq = 0.00;
float filtered_id = 0.00;
float filtered_iq = 0.00;

float sin_lut[LUT_SIZE];
float cos_lut[LUT_SIZE];
float theta;

float theta_mech;
float theta_elec;

float Vd = 0.0f;
float Vq = 0.0f;

float sin_theta;
float cos_theta;
//float zero_offset = 0.36+21.991148575;
float zero_offset = 4.56206417;
float sp_input;

float target_id = 0.00;
float target_iq = 0.00;

float target_speed = 0.0f;
float last_target_speed = 0.0f;
float current_speed = 0.0f;

float target_degree = 180.0f;
float current_degree = 0.0f;

float target_torque = 0.0f;
float current_torque = 0.0f;

int position_loopcount;

uint8_t input_mode = 0;
uint8_t btn_flag = 0;
uint8_t btn_state = 0;
uint8_t pot_not_0point_flag = 0;
uint16_t adc_pot;

PI_Controller pi_id = {0.042412f, 86.70796f, 0.0000833f, 0.0f, 6.2f};
PI_Controller pi_iq = {0.042412f, 86.70796f, 0.0000833f, 0.0f, 6.2f};
PI_Controller pi_speed = {0.01f, 0.1f, 0.001f, 0.0f, 6.0f};
PID_Controller pid_position = {4.1f, 0.00f,0.21 , 0.001f, 0.0f, 3.0f};

//motor mode
CONTROL_MODE controller_mode = TORQUE_CONTROL_MODE;
CONTROL_MODE last_mode = UNKNOW_CONTROL_MODE;

// usb interface cycle time variables
uint32_t previous_milliseccond = 0;
uint32_t period_time = 20;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
float covt_adcval_to_current(uint16_t adc);
float covt_adcval_to_current_phase_a(uint16_t adc);
float covt_adcval_to_current_phase_b(uint16_t adc);
float covt_adcval_to_current_phase_c(uint16_t adc);
float calibrate_offset_phase_a();
float calibrate_offset_phase_b();
float calibrate_offset_phase_c();
float convt_adc_to_vbus(uint16_t adc);
void I2C_Recover(void);
float update_pi(PI_Controller *pi, float error);
float update_pid(PID_Controller *pid, float error);

//Credit: [sirojudinMunir]
void init_trig_lut(void);
void norm_angle_rad(float *theta);
float fast_sin(float theta);
float fast_cos(float theta);
void pre_calc_sin_cos(float theta, float *sin_theta, float *cos_theta);
void clarke_transform(float ia, float ib, float *i_alpha, float *i_beta);
void park_transform(float i_alpha, float i_beta, float sin_theta, float cos_theta, float *id, float *iq);
void clarke_park_transform(float ia, float ib, float sin_theta, float cos_theta, float *id, float *iq);
void inverse_park_transform(float vd, float vq, float sin_theta, float cos_theta, float *valpha, float *vbeta);
void inverse_clarke_transform(float valpha, float vbeta, float *va, float *vb, float *vc);
void svpwm(float valpha, float vbeta, float vbus, uint32_t pwm_period,uint32_t *pwm_u, uint32_t *pwm_v, uint32_t *pwm_w);
void open_loop_voltage_control( float vd_ref, float vq_ref, float angle_rad);
void foc_cal_encoder_misalignment();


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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  //DRV8302 CONFIG
  HAL_GPIO_WritePin(EN_GATE_GPIO_Port, EN_GATE_Pin, 1);
  HAL_GPIO_WritePin(M_PWM_GPIO_Port, M_PWM_Pin, 0);
  HAL_GPIO_WritePin(M_OC_GPIO_Port, M_OC_Pin, 0);
  HAL_GPIO_WritePin(OC_ADJ_GPIO_Port, OC_ADJ_Pin, 1);
  HAL_GPIO_WritePin(GAIN_GPIO_Port, GAIN_Pin, 1);
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);

  //start base timer2
  HAL_TIM_Base_Start_IT(&htim2);

  //start adc injection for current sensor
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  HAL_ADCEx_InjectedStart_IT(&hadc1);

  //start PWM out motor phase A ,phase B ,phase C
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_Delay(500);

  init_trig_lut();
  HAL_Delay(100);

  //calibrate phase current sensor
  v_offset_phase_a = calibrate_offset_phase_a();
  v_offset_phase_b = calibrate_offset_phase_b();

  HAL_Delay(100);
  //start i2c dma as5600
  HAL_I2C_Mem_Read_DMA(&hi2c1, 0x6C, 0x0C, I2C_MEMADD_SIZE_8BIT, as5600_rx_buf, 2);
  HAL_Delay(100);
//  foc_cal_encoder_misalignment();
  HAL_Delay(100);
  calibration_flag = 1;
  //start spi CAN
  can_state = CANSPI_Initialize();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	if (HAL_GetTick() - previous_milliseccond > period_time){

		float plot_data[16];
		uint16_t len = 0;

		switch (controller_mode) {
		case TORQUE_CONTROL_MODE:
			target_torque = target_iq * TORQ_CONST;
			current_torque = filtered_iq * TORQ_CONST;

			plot_data[len++] = target_iq;
			plot_data[len++] = id;
			plot_data[len++] = iq;
			break;
		case SPEED_CONTROL_MODE:
			plot_data[len++] = target_speed;
			plot_data[len++] = current_speed;
			break;
		case POSITION_CONTROL_MODE:
			plot_data[len++] = target_degree;
			plot_data[len++] = current_degree;
			break;
		case CAL_ENCODER:
			plot_data[len++] = theta_mech;
			plot_data[len++] = theta_elec;
			break;
		default:
			break;
		}

		send_data_float(plot_data, len);
	    if (controller_mode != last_mode) {
	    	last_mode = controller_mode;

	    	HAL_Delay(2);
	    	erase_graph(); HAL_Delay(2);
			switch (controller_mode) {
			case TORQUE_CONTROL_MODE:
				send_data_float(plot_data, len); HAL_Delay(2);
				change_title("CURRENT CONTROL MODE"); HAL_Delay(10);
				change_legend(0, "Iq_sp"); HAL_Delay(10);
				change_legend(1, "Id"); HAL_Delay(10);
				change_legend(2, "Iq"); HAL_Delay(10);
				break;
			case SPEED_CONTROL_MODE:
				send_data_float(plot_data, len); HAL_Delay(2);
				change_title("SPEED CONTROL MODE"); HAL_Delay(10);
				change_legend(0, "set point"); HAL_Delay(10);
				change_legend(1, "rpm"); HAL_Delay(10);
				break;
			case POSITION_CONTROL_MODE:
				send_data_float(plot_data, len); HAL_Delay(2);
				change_title("POSITION CONTROL MODE"); HAL_Delay(10);
				change_legend(0, "set point"); HAL_Delay(10);
				change_legend(1, "actual angle"); HAL_Delay(10);
				break;
			case CAL_ENCODER:
				send_data_float(plot_data, len); HAL_Delay(2);
				change_title("CALIBRATE ENCODER MODE"); HAL_Delay(10);
				change_legend(0, "theta mech"); HAL_Delay(10);
				change_legend(1, "theta elec"); HAL_Delay(10);
				calibration_flag = 0;
				HAL_Delay(100);
				foc_cal_encoder_misalignment();
				HAL_Delay(100);
				calibration_flag = 1;
				break;
			default:
				break;
			}
	    }
	    previous_milliseccond = HAL_GetTick() ;
	}


	if (HAL_GetTick() - previous_milliseccond1 > period_time1){



		txMessage.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
		txMessage.frame.id = 0x127; // ID can be between Hex1 and Hex7FF (1-2047 decimal)
		txMessage.frame.dlc = 8;
		txMessage.frame.data0 = (((int16_t)target_speed)+32000)& 0xff;
		txMessage.frame.data1 = (((int16_t)target_speed)+32000)>>8 & 0xff;
		txMessage.frame.data2 = (((int16_t)current_speed)+32000)& 0xff;
		txMessage.frame.data3 = (((int16_t)current_speed)+32000)>>8 & 0xff;
		txMessage.frame.data4 = (((int16_t)(target_torque*1000))+32000)& 0xff;;
		txMessage.frame.data5 = (((int16_t)(target_torque*1000))+32000)>>8 & 0xff;
		txMessage.frame.data6 = (((int16_t)(current_torque*1000))+32000)& 0xff;;
		txMessage.frame.data7 = (((int16_t)(current_torque*1000))+32000)>>8 & 0xff;
		CANSPI_Transmit(&txMessage);
		txMessage1.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
		txMessage1.frame.id = 0x128; // ID can be between Hex1 and Hex7FF (1-2047 decimal)
		txMessage1.frame.dlc = 8;
		txMessage1.frame.data0 = ((int16_t)(vbus*1000.00f)) &0xff;
		txMessage1.frame.data1 = ((int16_t)(vbus*1000.00f))>>8 &0xff;;
		txMessage1.frame.data2 = 0x00;
		txMessage1.frame.data3 = 0x00;
		txMessage1.frame.data4 = 0x00;
		txMessage1.frame.data5 = 0x00;
		txMessage1.frame.data6 = 0x00;
		txMessage1.frame.data7 = 0x00;
		CANSPI_Transmit(&txMessage1);


		if(CANSPI_Receive(&rxMessage))
		{
			if (rxMessage.frame.id == 0x111){
				controller_mode = rxMessage.frame.data0 ;
				switch (controller_mode){
				case TORQUE_CONTROL_MODE:
					sp_input = ((float)((rxMessage.frame.data1)| (rxMessage.frame.data2)<<8)-32000)/1000;
					break;
				case SPEED_CONTROL_MODE:
					sp_input = ((float)((rxMessage.frame.data3)| (rxMessage.frame.data4)<<8)-32000);
					break;
				case POSITION_CONTROL_MODE:
					sp_input = ((float)((rxMessage.frame.data5)| (rxMessage.frame.data6)<<8)-32000);
					break;
				default:
					break;
				}
			}
		}
		btn_state = HAL_GPIO_ReadPin(BTN_GPIO_Port, BTN_Pin);
		if(btn_state == 0 && btn_flag == 0){
			input_mode++;
			btn_flag =1;
			sp_input = 0;
		}
		else if(btn_state == 1){
			btn_flag = 0;
		}

		if (input_mode >=2){
			input_mode = 0;

			HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 1);
			pot_not_0point_flag = 0;
		}

		if(input_mode){
			if (adc_pot > 30 && pot_not_0point_flag == 0){
				pot_not_0point_flag = 1;
			}else if(pot_not_0point_flag != 1){
				pot_not_0point_flag = 2;
			}
			if(pot_not_0point_flag == 2){
				HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, 0);
				switch (controller_mode){
				case TORQUE_CONTROL_MODE:
					sp_input = (float)adc_pot * (100.0f/4096.0f)/1000;
					break;
				case SPEED_CONTROL_MODE:
					sp_input = (float)adc_pot * (1000.0f/4096.0f);
					break;
				case POSITION_CONTROL_MODE:
					sp_input = (float)adc_pot * (360.0f/4096.0f);
					break;
				default:
					break;
				}
			}else{
				HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
			}

		}

		previous_milliseccond1 = HAL_GetTick() ;
	}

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 15;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 5;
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

  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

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
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_1;
  sConfigInjected.InjectedRank = 1;
  sConfigInjected.InjectedNbrOfConversion = 4;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_15CYCLES;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONVEDGE_FALLING;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.InjectedOffset = 0;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_2;
  sConfigInjected.InjectedRank = 2;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = 3;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configures for the selected ADC injected channel its corresponding rank in the sequencer and its sample time
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_5;
  sConfigInjected.InjectedRank = 4;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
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
  htim1.Init.Prescaler = 5-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 1000-1;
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
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 1000-2;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 7;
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
  htim2.Init.Prescaler = 60-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1000-1;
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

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
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DC_CAL_Pin|GAIN_Pin|M_PWM_Pin|M_OC_Pin
                          |OC_ADJ_Pin|EN_GATE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CAN_CS_GPIO_Port, CAN_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN_Pin */
  GPIO_InitStruct.Pin = BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DC_CAL_Pin GAIN_Pin M_PWM_Pin M_OC_Pin
                           OC_ADJ_Pin EN_GATE_Pin */
  GPIO_InitStruct.Pin = DC_CAL_Pin|GAIN_Pin|M_PWM_Pin|M_OC_Pin
                          |OC_ADJ_Pin|EN_GATE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : CAN_CS_Pin */
  GPIO_InitStruct.Pin = CAN_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CAN_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


//float calculate_idc(FOC_Variables foc, float v_dc, float efficiency) {
//    // ป้องกันการหารด้วยศูนย์
//    if (v_dc < 1.0f) return 0.0f;
//
//    float p_ac = 1.5f * (foc.vd * foc.id + foc.vq * foc.iq);
//
//    float i_dc = (p_ac / efficiency) / v_dc;
//
//    return i_dc;
//}

/**
 * @brief covt_adcval_to_current convert adc value from current sensor to current unit Amp
 * @param adc value from current sensor
 *
 * @retval current unit Amp
 * */
float covt_adcval_to_current_phase_a(uint16_t adc){
	float v_out = (float)adc * (v_ref / adc_resolution);
	float current = (v_out - v_offset_phase_a) / sensitivity;
	return current;
}

float covt_adcval_to_current_phase_b(uint16_t adc){
	float v_out = (float)adc * (v_ref / adc_resolution);
	float current = (v_out - v_offset_phase_b) / sensitivity;
	return current;
}

/**
 * @brief calibrate_offset
 *
 *@retval voltage offset unit Volt
 * */
float calibrate_offset_phase_a() {
  long sum = 0;
  int samples = 100;
  for(int i = 0; i < samples; i++) {
    sum += adc_a;
    HAL_Delay(2);
  }
  float avg_adc = (float)sum / samples;
  return avg_adc * (v_ref / adc_resolution);
}

float calibrate_offset_phase_b() {
  long sum = 0;
  int samples = 100;
  for(int i = 0; i < samples; i++) {
    sum += adc_b;
    HAL_Delay(2);
  }
  float avg_adc = (float)sum / samples;
  return avg_adc * (v_ref / adc_resolution);
}


/**
 * @brief convt_adc_to_vbus convert adc value from bus voltage sensor to voltage unit Volt
 * @param adc value from bus voltage sensor
 *
 * @retval voltage unit Volt
 * */
float convt_adc_to_vbus(uint16_t adc){
	float v_pvdd = (float)adc * VOLT_STEP;
	return v_pvdd;
}


/**
 * @brief reset I2C
 *
 *@retval none
 * */
void I2C_Recover(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    // ปิด I2C
    HAL_I2C_DeInit(&hi2c1);

    // ตั้งค่าขา SCL เป็น Output และ Toggle เพื่อไล่ข้อมูลที่ค้าง
    GPIO_InitStruct.Pin = GPIO_PIN_6; // เปลี่ยนตามขา SCL ของคุณ
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    for(int i=0; i<9; i++) {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_6);
        HAL_Delay(1);
    }

    // เริ่มต้น I2C ใหม่อีกครั้ง
    HAL_I2C_Init(&hi2c1);
}

float update_pi(PI_Controller *pi, float error) {

    float p_term = pi->Kp * error;
    pi->integral += pi->Ki * pi->Ts * error;
    if (pi->integral > pi->out_max) pi->integral = pi->out_max;
    else if (pi->integral < -pi->out_max) pi->integral = -pi->out_max;
    float output = p_term + pi->integral;
    if (output > pi->out_max) output = pi->out_max;
    else if (output < -pi->out_max) output = -pi->out_max;

    return output;
}

float update_pid(PID_Controller *pid, float error) {
	float d_filtered = 0.0f;
	float d_alpha_filter = 0.85f;
    float p_term = pid->Kp * error;

    float error_derivative = (error - pid->last_error) / pid->Ts;
    d_filtered = (1.0f - d_alpha_filter) * d_filtered + d_alpha_filter * error_derivative;
    float d_term = d_filtered * pid->Kd;
    pid->last_error = error;

    float new_integral = pid->integral + error * pid->Ki * pid->Ts;

    float output = p_term + d_term + new_integral;

    // Anti-windup with clamping
    if (output > pid->out_max) {
        output = pid->out_max;
        if ((output - (p_term + d_term)) * error <= 0) {
            pid->integral = new_integral;
        }
    }
    else if (output < -pid->out_max) {
        output = -pid->out_max;
        if ((output - (p_term + d_term)) * error <= 0) {
            pid->integral = new_integral;
        }
    }
    else {
        pid->integral = new_integral;
    }

    return output;
}

void init_trig_lut(void) {
    for (int i = 0; i < LUT_SIZE; ++i) {
        float angle = i * LUT_STEP;
        sin_lut[i] = sinf(angle);
        cos_lut[i] = cosf(angle);
    }
}

void norm_angle_rad(float *theta) {
    while (*theta < 0) *theta += TWO_PI;
    while (*theta >= TWO_PI) *theta -= TWO_PI;
}

float fast_sin(float theta) {
	norm_angle_rad(&theta);
    float index_f = theta / LUT_STEP;
    int index = (int)index_f;
    float frac = index_f - index;

    int next_index = (index + 1) % LUT_SIZE;

    return sin_lut[index] * (1.0f - frac) + sin_lut[next_index] * frac;
}

float fast_cos(float theta) {
	norm_angle_rad(&theta);
    float index_f = theta / LUT_STEP;
    int index = (int)index_f;
    float frac = index_f - index;

    int next_index = (index + 1) % LUT_SIZE;

    return cos_lut[index] * (1.0f - frac) + cos_lut[next_index] * frac;
}

void pre_calc_sin_cos(float theta, float *sin_theta, float *cos_theta) {
    *sin_theta = fast_sin(theta);
    *cos_theta = fast_cos(theta);
}

// Clarke transform
void clarke_transform(float ia, float ib, float *i_alpha, float *i_beta) {

    *i_alpha = ia;
    *i_beta  = ONE_BY_SQRT3 * ia + TWO_BY_SQRT3 * ib;
}

// Park transform
void park_transform(float i_alpha, float i_beta, float sin_theta, float cos_theta, float *id, float *iq) {

    *id = i_alpha * cos_theta + i_beta * sin_theta;
    *iq = i_beta * cos_theta - i_alpha * sin_theta;
}

// Fast combined Clarke + Park Transform
void clarke_park_transform(float ia, float ib, float sin_theta, float cos_theta, float *id, float *iq) {
    // Clarke transform
    float i_alpha = ia;
    float i_beta  = ONE_BY_SQRT3 * ia + TWO_BY_SQRT3 * ib;

    // Park transform
    *id = i_alpha * cos_theta + i_beta * sin_theta;
    *iq = i_beta * cos_theta - i_alpha * sin_theta;
}

// Inverse Park Transform
void inverse_park_transform(float vd, float vq, float sin_theta, float cos_theta, float *valpha, float *vbeta) {
    *valpha = vd * cos_theta - vq * sin_theta;
    *vbeta  = vd * sin_theta + vq * cos_theta;
}

// Inverse Clarke Transform
void inverse_clarke_transform(float valpha, float vbeta, float *va, float *vb, float *vc) {
    *va = valpha;
    *vb = -0.5f * valpha + SQRT3_BY_TWO * vbeta;   // cos(120°), sin(120°)
    *vc = -0.5f * valpha - SQRT3_BY_TWO * vbeta;
}

/**
 * @brief Space Vector PWM Modulation
 * @param valpha Alpha component of voltage vector
 * @param vbeta Beta component of voltage vector
 * @param vbus DC bus voltage
 * @param pwm_period Full PWM period value
 * @param pwm_u Output duty cycle for phase U (0 to pwm_period)
 * @param pwm_v Output duty cycle for phase V
 * @param pwm_w Output duty cycle for phase W
 */
void svpwm(float valpha, float vbeta, float vbus, uint32_t pwm_period,
          uint32_t *pwm_u, uint32_t *pwm_v, uint32_t *pwm_w)
{
    // 1. Normalize voltages by vbus
    float alpha = valpha / vbus;
    float beta = vbeta / vbus;

    // 2. Sector determination
    uint8_t sector;
    if (beta >= 0.0f) {
        if (alpha >= 0.0f) {
            sector = (ONE_BY_SQRT3 * beta > alpha) ? 2 : 1;  // 1/sqrt(3) ≈ 0.577
        } else {
            sector = (-ONE_BY_SQRT3 * beta > alpha) ? 3 : 2;
        }
    } else {
        if (alpha >= 0.0f) {
            sector = (-ONE_BY_SQRT3 * beta > alpha) ? 5 : 6;
        } else {
            sector = (ONE_BY_SQRT3 * beta > alpha) ? 4 : 5;
        }
    }

    // 3. Calculate active vector times
    int32_t t1, t2;
    switch(sector) {
        case 1:
            t1 = (int32_t)((alpha - ONE_BY_SQRT3 * beta) * pwm_period);
            t2 = (int32_t)(TWO_BY_SQRT3 * beta * pwm_period);
            *pwm_u = (pwm_period + t1 + t2) / 2;
            *pwm_v = *pwm_u - t1;
            *pwm_w = *pwm_v - t2;
            break;

        case 2:
            t1 = (int32_t)((alpha + ONE_BY_SQRT3 * beta) * pwm_period);
            t2 = (int32_t)((-alpha + ONE_BY_SQRT3 * beta) * pwm_period);
            *pwm_v = (pwm_period + t1 + t2) / 2;
            *pwm_u = *pwm_v - t2;
            *pwm_w = *pwm_u - t1;
            break;

        case 3:
            t1 = (int32_t)(TWO_BY_SQRT3 * beta * pwm_period);
            t2 = (int32_t)((-alpha - ONE_BY_SQRT3 * beta) * pwm_period);
            *pwm_v = (pwm_period + t1 + t2) / 2;
            *pwm_w = *pwm_v - t1;
            *pwm_u = *pwm_w - t2;
            break;

        case 4:
            t1 = (int32_t)((-alpha + ONE_BY_SQRT3 * beta) * pwm_period);
            t2 = (int32_t)(-TWO_BY_SQRT3 * beta * pwm_period);
            *pwm_w = (pwm_period + t1 + t2) / 2;
            *pwm_v = *pwm_w - t2;
            *pwm_u = *pwm_v - t1;
            break;

        case 5:
            t1 = (int32_t)((-alpha - ONE_BY_SQRT3 * beta) * pwm_period);
            t2 = (int32_t)((alpha - ONE_BY_SQRT3 * beta) * pwm_period);
            *pwm_w = (pwm_period + t1 + t2) / 2;
            *pwm_u = *pwm_w - t1;
            *pwm_v = *pwm_u - t2;
            break;

        case 6:
            t1 = (int32_t)(-TWO_BY_SQRT3 * beta * pwm_period);
            t2 = (int32_t)((alpha + ONE_BY_SQRT3 * beta) * pwm_period);
            *pwm_u = (pwm_period + t1 + t2) / 2;
            *pwm_w = *pwm_u - t2;
            *pwm_v = *pwm_w - t1;
            break;
    }

    // 4. Clamp outputs to valid range
    *pwm_u = (*pwm_u > pwm_period) ? pwm_period : *pwm_u;
    *pwm_v = (*pwm_v > pwm_period) ? pwm_period : *pwm_v;
    *pwm_w = (*pwm_w > pwm_period) ? pwm_period : *pwm_w;
}

void open_loop_voltage_control( float vd_ref, float vq_ref, float angle_rad) {
    uint32_t da, db, dc;

    float valpha, vbeta;
    float sin_theta, cos_theta;
    pre_calc_sin_cos(angle_rad, &sin_theta, &cos_theta);
    inverse_park_transform(vd_ref, vq_ref, sin_theta, cos_theta, &valpha, &vbeta);
    svpwm(valpha, vbeta, vbus, PWM_PERIOD, &da, &db, &dc);

	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, da);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, db);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, dc);

}

void foc_cal_encoder_misalignment() {
  open_loop_voltage_control(1.0f, 0.0f, 0.0f);
  HAL_Delay(1000);
  float rad_offset = 0.0f;
  for (int i = 0; i < 100; i++) {
    rad_offset += DEG_TO_RAD(current_degree);
    HAL_Delay(1);
  }
  HAL_Delay(500);
  open_loop_voltage_control(0.0f, 0.0f, 0.0f);
  rad_offset = rad_offset / (float)100;
  zero_offset = rad_offset;

}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance == I2C1) {

        raw_angle = ((as5600_rx_buf[0] & 0x0F) << 8) | as5600_rx_buf[1];
        degree = (raw_angle * 360.0f) / 4096.0f;
        HAL_I2C_Mem_Read_DMA(&hi2c1, 0x6C, 0x0C, I2C_MEMADD_SIZE_8BIT, as5600_rx_buf, 2);
    }
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {

        last_degree = current_degree;
        current_degree = (raw_angle * 360.0f) / 4096.0f;
        delta_degree = current_degree - last_degree;

        if (delta_degree > 180.0f) delta_degree -= 360.0f;
        else if (delta_degree < -180.0f) delta_degree += 360.0f;
        rpm = (delta_degree / 360.0f) / sampling_time * 60.0f;

        float alpha = 0.2f; // ค่าระหว่าง 0.1 - 0.5 (ยิ่งน้อยยิ่งนิ่งแต่ยิ่งช้า)
        filtered_rpm = (alpha * rpm) + ((1.0f - alpha) * filtered_rpm);
        current_speed = filtered_rpm;

        switch (controller_mode){
        case TORQUE_CONTROL_MODE :
        	target_iq = sp_input/TORQ_CONST;
        	break;
        case SPEED_CONTROL_MODE :
        	if (sp_input > target_speed){
        		target_speed++;
        	}
        	else if (sp_input < target_speed){
        		target_speed--;
        	}
//        	target_speed = sp_input;
        	target_iq = update_pi(&pi_speed, target_speed - current_speed);
        	break;
        case POSITION_CONTROL_MODE:
//        	position_loopcount++;
//        	if (position_loopcount >=10){
        		target_degree = sp_input;
        		float error = target_degree - current_degree;

        		while (error > 180)  error -= 360;
        		while (error < -180) error += 360;
        		target_iq = update_pid(&pid_position,error);
//        		position_loopcount = 0;
//        	}
//        	target_iq = update_pi(&pi_speed, target_speed - current_speed);
        	break;
	     default:
	        break;
        }

    }
}

float test_Vq = 0.0f;


void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc){

	adc_a = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
	adc_b = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
	adc_vbus = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_4);
	adc_pot = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);

	current_phase_a = covt_adcval_to_current_phase_a(adc_a);
	current_phase_b = covt_adcval_to_current_phase_b(adc_b);

	theta_mech = (raw_angle * TWO_PI) / 4096.0f;
	theta_elec = ((theta_mech - (TWO_PI - zero_offset)) * POLE_PAIRS);
	norm_angle_rad(&theta_elec);
	pre_calc_sin_cos(theta_elec, &sin_theta, &cos_theta);

	clarke_park_transform(current_phase_a, current_phase_b, sin_theta, cos_theta, &id, &iq);
	if(calibration_flag){

		const float alpha_i_filt = 0.1f;
		filtered_id = (1.0f - alpha_i_filt) * filtered_id + alpha_i_filt * id;
		filtered_iq = (1.0f - alpha_i_filt) * filtered_iq + alpha_i_filt * iq;

		Vd = update_pi(&pi_id, target_id - filtered_id);
		Vq = update_pi(&pi_iq, target_iq - filtered_iq);

		float valpha, vbeta;
		inverse_park_transform(Vd, Vq, sin_theta, cos_theta, &valpha, &vbeta);

		uint32_t u, v, w;
		vbus = convt_adc_to_vbus(adc_vbus);
		svpwm(valpha, vbeta, vbus, PWM_PERIOD, &u, &v, &w);

		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, u);
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, v);
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, w);

//		open_loop_voltage_control(0.0f, test_Vq, theta_elec);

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
