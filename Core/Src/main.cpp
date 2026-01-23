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
#include "string.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <iostream>
#include <limits>
#include "lcd.h"
#include "LEDArray.h"
#include "funkSteckdose.h"
#include "mfcc.h"
#include "kws.h"
#include "arm_math.h"

//konstanten
const int I2S_BUF_SIZE = 1000;
const int totalBuffer = 16000;
#define MFCC_IN_SIZE 800
#define MFCC_STEP_SIZE 320
#define MFCC_OUT_SIZE 10
#define PRERECORD 4000

//optimization variables (ms)
#define CLAPTHRESHHOLD 10000 // 80000 ohne dc filter /15000 with dc filter
#define SPEECHTHRESHHOLD 500
#define LISTEN_TIMEOUT_MS  60000
#define Clap_Cooldown 500

volatile uint32_t clapTime=0;
volatile uint8_t audioReady = 0;
volatile uint8_t audioHalf = 0;
volatile uint8_t isRecording=0;
volatile uint8_t isFinished=0;
volatile uint16_t recordIndex=0;
volatile uint16_t preBufferIndex=0;

int recordStart;
int duration;
int value;
bool lockForever=0;
bool isOn=0;
int click_Count=0;
//arrays
uint16_t inputBuffer[I2S_BUF_SIZE*2]; // merge 2 consecutive values
int32_t mergedFrame[I2S_BUF_SIZE/4]; // Why divide by 4?
int32_t testbuffer[totalBuffer];
int32_t preBuffer[PRERECORD];

//bandpass
#define FS_HZ     16000.0f //freq der aufnahme
#define HP_CUT_HZ 200.0f     //hp grenze
#define LP_CUT_HZ 3400.0f    // lp grenze


float hp_a = 0.92446525f;//e^2pi*hp/fs_hz


float lp_a = 0.26311163f;

float hp_y = 0.0f, hp_x_prev = 0.0f;
float lp_y = 0.0f;


uint16_t pins[]={
		GPIO_PIN_15,GPIO_PIN_11,GPIO_PIN_10,GPIO_PIN_9,GPIO_PIN_8,GPIO_PIN_6,GPIO_PIN_5,GPIO_PIN_4,GPIO_PIN_3,GPIO_PIN_1,

};



//objekte

LEDArray bar(GPIOB,pins,10);
MFCC* mfcc = new MFCC(MFCC_OUT_SIZE, MFCC_IN_SIZE, 2);
KWS* kws=new KWS();

LCD_HandleTypeDef Display;






typedef enum {
    STATE_IDLE,
    STATE_LISTENING
} system_state_t;

system_state_t systemState = STATE_IDLE;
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

ETH_TxPacketConfig TxConfig;
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

ADC_HandleTypeDef hadc1;

ETH_HandleTypeDef heth;

I2C_HandleTypeDef hi2c2;

I2S_HandleTypeDef hi2s2;
DMA_HandleTypeDef hdma_spi2_rx;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ETH_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2S2_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int32_t bandpass(int32_t x)
{
    // High-pass
    // y[n] = a*(y[n-1] + x[n] - x[n-1])
    float xf = (float)x;
    hp_y = hp_a * (hp_y + xf - hp_x_prev);
    hp_x_prev = xf;

    // Low-pass
    // y[n] = (1-a)*x[n] + a*y[n-1]
    lp_y = (1.0f - lp_a) * hp_y + lp_a * lp_y;

    return (int32_t)lp_y;
}
void testLEDBarWithPot(){

HAL_ADC_Start(&hadc1);
HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);//wait
 value = HAL_ADC_GetValue(&hadc1);//0-->4000  400*10

bar.setnleds(round(value/400));


//bar.restleds();

HAL_Delay(100);

}
void SteckdoseEin(){
	funkSteckdose Steckdose(htim2);
//	for (int i = 0; i < 50; ++i){
Steckdose.ein();
//HAL_Delay(10);
//}
}
void SteckdoseAus(){
	funkSteckdose Steckdose(htim2);


Steckdose.aus();

}
void processHalfBuffer(uint16_t* buf)
{
	char msg[64];
    for (int i = 0; i < I2S_BUF_SIZE/4; ++i) {

        uint32_t hi = buf[4*i];
        uint32_t lo = buf[4*i + 1];

        uint32_t raw = (hi << 16) | lo;
        int32_t temp = (int32_t)raw;
        int32_t pcm = temp >> 14;

        //dc offset remove (only testing)
        static int32_t dc_offset = 0;
        dc_offset = (dc_offset * 31 + pcm) >> 5;//equivqlent qnd fqster than dc_offset=0.93*dc_offset+0.03*pcm
        pcm = pcm - dc_offset;

        //bandpass
        pcm = bandpass(pcm);
//		   snprintf(msg, sizeof(msg), "pcm: %ld \r\n", pcm);
//		   	  HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);



        mergedFrame[i] = pcm; // oder mergedFrame[offset + i] bei Streaming
        //prebuffer wird immer aufgenommen (kein uberschreitung nötig)
        preBuffer[preBufferIndex] = pcm;
        preBufferIndex++;
        if (preBufferIndex >= 4000) {
            preBufferIndex = 0;
        }
        if (isRecording && recordIndex < 16000) {
        	testbuffer[recordIndex++] = pcm;


            if (recordIndex >= 16000) {
                isRecording = 0;   // Aufnahme beenden
                isFinished  = 1;
            }
        }
    }
}


void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s){
	if(hi2s->Instance==SPI2){
		audioHalf = 1;
        processHalfBuffer(&inputBuffer[0]);

	}

}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s){
	if(hi2s->Instance==SPI2){
		audioReady=1;
        processHalfBuffer(&inputBuffer[I2S_BUF_SIZE]);

	}
	//value = HAL_GetTick();
}

int extract_features(){


	//filling of mMFCC
	  char msg[64];

	float mfccInputFrame[MFCC_IN_SIZE]; // input frame of mfcc
	q7_t mfccOutTmp[MFCC_OUT_SIZE]; // result of mfcc
	int feature_counter = 0;
	for (int i = 0; i <= 16000-800; i+=MFCC_STEP_SIZE, //- inputsize fixed it
	feature_counter++) {
	for (int j = 0; j < MFCC_IN_SIZE; j++) {

	mfccInputFrame[j] = (float) testbuffer[i+j];
	//printf("%f, ", mfccInputFrame[j]);

	}
	mfcc->mfcc_compute(mfccInputFrame, mfccOutTmp);

	for (int k = 0; k < MFCC_OUT_SIZE; k++) {

	kws->mMFCC[feature_counter][k] = (ai_float) mfccOutTmp[k];// !!!! PREPARE MFCC VALUES AS INPUT FOR NN
	}
	if (feature_counter >= 47) break;// das NN expects 48 windows(frames)
	}


	//neural network

	int wordIndex=kws->runInference(1);
	std::string Word=kws->indexToWord(wordIndex);
//	printf("Ergebnis wort: %s \r\n",Word.c_str()); //cant use normal cpp strings in c so (to_cstr)
	snprintf(msg, sizeof(msg), "Ergebnis: %s\r\n", Word.c_str());

	HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);


	return wordIndex;
}
int32_t calc_rms_q0(const int32_t* x, int n)//function to calculate rms of mergedframe
{
    int64_t acc = 0;
    for (int i = 0; i < n; i++) {
        int64_t v = x[i];
        acc += v * v;
    }
    int64_t mean = acc / n;
    return (int32_t)sqrt((double)mean);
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
  MX_DMA_Init();
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_I2S2_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */

//initialize disp
  Display.i2c_addr= (0x27<<1);
  Display.i2c=&hi2c2;//benutze i2c2
  Display.backlight_enable=1;
  LCD_Begin(&Display);
  LCD_SetCursor(&Display, 1, 1);


	  //SteckdoseAus();
	  HAL_I2S_Receive_DMA(&hi2s2, &inputBuffer[0], I2S_BUF_SIZE);
	  while (!audioReady) {

	  }
	  int16_t minVal = 32767;
	  int16_t maxVal = -32768;

	  for (int i = 0; i < I2S_BUF_SIZE; ++i) {
	      if (inputBuffer[i] < minVal) minVal = inputBuffer[i];
	      if (inputBuffer[i] > maxVal) maxVal = inputBuffer[i];
	  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

	  char msg[64];

//	  int32_t minVal =  std::numeric_limits<int>::max();
//	  int32_t maxVal = std::numeric_limits<int>::min();
//	  int32_t peak;
//	  for (int i = 0; i < I2S_BUF_SIZE/4; ++i)
//	  {
//	      int32_t v = mergedFrame[i];
//	      if (v < minVal) minVal = v;
//	      if (v > maxVal) maxVal = v;
//
//	  }


//	  peak = maxVal - minVal; //amplitude

	  int32_t rms_peak= calc_rms_q0(mergedFrame, I2S_BUF_SIZE/4);
	  if (rms_peak < 0) rms_peak = 0;

//500
	  if (rms_peak > 10000) {

		  snprintf(msg, sizeof(msg), "peak: %ld \r\n", rms_peak);
		  	   	  HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);

	  } //can be optimized


	  int leds = round( rms_peak / 1000);             // 0…10 LEDs   1500

	  bar.setnleds(leds);
	  if (systemState == STATE_IDLE ) {

	      if (rms_peak > CLAPTHRESHHOLD) {

	          systemState = STATE_LISTENING;
	          clapTime=HAL_GetTick();
		   	  isOn=0;
	          LCD_Clear(&Display);
	          LCD_Print(&Display, "Listening...");

			   	HAL_UART_Transmit(&huart3, (uint8_t*)("CLap \r\n"), strlen("CLAP \r\n"), HAL_MAX_DELAY);

	      }
	  }
	  //aufnahme test
if(systemState==STATE_LISTENING){


if(!isRecording && rms_peak >SPEECHTHRESHHOLD&&(HAL_GetTick()-clapTime)>Clap_Cooldown){//two gets recognized immediately after clap
		  recordStart = HAL_GetTick(); //start time
		  snprintf(msg, sizeof(msg), "aufnahme begiinnt...%d",1);

		 	  HAL_UART_Transmit(&huart3,(uint8_t*)msg , strlen(msg), HAL_MAX_DELAY);
		 	  uint16_t lastSample=preBufferIndex; //3998,3999,0,1,2....3997 (last 4000)
		 	  for(int i=0; i<PRERECORD;i++){
		 		  testbuffer[i]=preBuffer[lastSample];
		 		  lastSample++;
		 		  if(lastSample>=PRERECORD){
		 			  lastSample=0;
		 		  }
		 	  }
		 	  recordIndex=PRERECORD;
		 	    isFinished  = 0;
		 	    isRecording = 1;
}

//hrrhrhhr
	  if(isFinished){
		  isFinished=0;
		   duration = HAL_GetTick()-recordStart;
		   snprintf(msg, sizeof(msg), "duration: %ld \r\n", duration);
		   	  HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);

		   	HAL_UART_Transmit(&huart3, (uint8_t*)("Feature extraction started\r\n"), strlen("Feature extraction started\r\n"), HAL_MAX_DELAY);
		   	  int wordIdx=extract_features();

		   HAL_UART_Transmit(&huart3, (uint8_t*)("Feature extraction ended\r\n"), strlen("Feature extraction ended\r\n"), HAL_MAX_DELAY);

		   	   if(wordIdx==3){//off always possible
		   		  SteckdoseAus();
		   		  lockForever=0;
		   		  isOn=0;
		   		LCD_Clear(&Display);
		   		LCD_Print(&Display, "turning off...");
		   		HAL_Delay(3000);
		   		LCD_Clear(&Display);
		   		systemState=STATE_IDLE;
		   		continue;
		   	  }
			   	  if(wordIdx ==2){//on
					   HAL_UART_Transmit(&huart3, (uint8_t*)("your mom gay"), strlen("your mom gay"), HAL_MAX_DELAY);


			   		LCD_Clear(&Display);
			   		LCD_Print(&Display, "1. Forever");
			   		LCD_SetCursor(&Display, 1, 0);
			   		LCD_Print(&Display, "2. 10 min");
			   		isOn=true;


			   	  }
		   	  else if(wordIdx==4 && isOn){//one
		   		LCD_Clear(&Display);
		   		LCD_Print(&Display, "1. Forever");
		   		SteckdoseEin();
		   		lockForever=1;
		   		systemState=STATE_IDLE;//konnte problematisch sein
		   		isOn=0;

		   	  }
		   	  else if(wordIdx==5 && isOn){//two
		   		LCD_Clear(&Display);
		   	    LCD_Print(&Display, "2. 10 min");
		   	    HAL_Delay(60000);
		   	    SteckdoseAus();
		   	  }
	  }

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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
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
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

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
  hi2c2.Init.ClockSpeed = 100000;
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
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_RX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_24B;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_16K;
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s2.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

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
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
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
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 4;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11
                          |LD3_Pin|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6|LD2_Pin|GPIO_PIN_8
                          |GPIO_PIN_9, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PC0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin PB1 PB10 PB11
                           LD3_Pin PB15 PB3 PB4
                           PB5 PB6 LD2_Pin PB8
                           PB9 */
  GPIO_InitStruct.Pin = LD1_Pin|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11
                          |LD3_Pin|GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4
                          |GPIO_PIN_5|GPIO_PIN_6|LD2_Pin|GPIO_PIN_8
                          |GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int __io_putchar(int ch)
{
uint8_t c[1];
c[0] = ch & 0x00FF;
HAL_UART_Transmit(&huart3, &*c, 1, 10);
return ch;
}
int _write(int file, char *ptr, int len){
	int DataIdx;
	for(DataIdx = 0; DataIdx < len; DataIdx++)
	{
	__io_putchar(*ptr++);
	}
	return len;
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
