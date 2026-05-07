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
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "alarm.h"
#include "tracking.h"
#include "pid.h"
#include "bmi088.h"
#include "YawPid.h"
#include "total_task.h"
#include "motor.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define		TIM_10MS_INTERRUPT_HANDLE	htim1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */





/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern uint16_t msg_8adc[8];

uint8_t g_ucUsart3ReceiveData; //保存串口三接收的数据

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

//10ms中断tim开始定时
HAL_TIM_Base_Init(&TIM_10MS_INTERRUPT_HANDLE);
HAL_TIM_Base_Start_IT(&TIM_10MS_INTERRUPT_HANDLE);

//初始化编码器
Encoder_Init();

//开始采样8路ADC任务：
Tracking_ReceiveADCData();



//初始化循迹PID:
/*6.5f 
  0.12f
  3.8f 
*/

Trace_PID_Init(6.5f,0.12f,3.8f);

//电机初始化：
Motor_Init();


//初始化BMI088：
BMI088_Init();
BMI088_Calibrate_Gyro(); //矫正零漂
YawPid_Init(); //初始化yaw角


HAL_UART_Receive_IT(&huart3,&g_ucUsart3ReceiveData,1); //串口三接收数据



//选择任务：(??如何手动选择？)
//task_start(TASK_2);


////速度pid初始化：
//SpeedPID_Init(&left_motor, 4.0f, 1.0f, 0.0f, 
//                   999, 30);
//SpeedPID_Init(&right_motor, 4.0f, 1.0f, 0.0f, 
//                   999, 30);
				   

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  //不间断任务，无需间隔：
	  //1.声光提示模块检测：
	  Alarm_Buzzer_LED_Task();
	  
	  
	  //2.更新8路ADC循迹数据：
	  Track_Sensor_Update();
	  
//	  			Trace_Control_Loop(bin);

		
/*调试*/	  
//	  for(int i=0;i<8;i++){
//		msg_8adc[i] = smooth[i];
//	  }  
//		  //输出八路循迹数据：
//	printf("%d,%d,%d,%d,%d,%d,%d,%d,%.2f\n",msg_8adc[0],msg_8adc[1],msg_8adc[2],msg_8adc[3],msg_8adc[4],msg_8adc[5],msg_8adc[6],msg_8adc[7],Tracking_getCenterPos_bin(bin));

	  
	//3.获取并输出左右电机编码器值：
	  //Encoder_getCounter();
	  //Motor_Set_SpeedPID(100,100);
	  //Motor_Set(200,200);
	//printf("vl,vr: %.2f,%.2f\n",Motor_getRPM_left(),Motor_getRPM_right());
	  
	
	  
	//小车控制主任务。间隔10ms执行：
	 flow_scheduler();
	
	//获取循迹状态码：
	printf("%d\n",Tracking_getStateCode (bin));
	
	//读取yaw角：
//	if(TIMit10ms == TIM_OK){
//		printf("%f,%.3f,%.3f\n",target_yaw,current_yaw,BMI088_Get_Yaw());
//		TIMit10ms = TIM_IDLE;
//	}
//	 
	  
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */



/*定时器10ms中断，用于编码器测速，电机速度pid*/
// 10ms 中断回调
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim == &TIM_10MS_INTERRUPT_HANDLE){
		static uint8_t cnt_10ms = 0;
		
		TIMit10ms = TIM_OK;
		
		if(cnt_10ms++ >= 5){
			TIMit50ms = TIM_OK;
			cnt_10ms = 0;
		}
	}
	
	
	
	
	
//    if(htim->Instance == TIM2) // 10ms定时器
//    {
//        // 左轮
//        pid_left.feedback  = Motor_getRPM_left();  // 你的测速函数
//        float pwm_left = SpeedPID_Calc(&pid_left);
//        Motor_Set_Left(pwm_left);

//        // 右轮
//        pid_right.feedback = Motor_getRPM_right();
//        float pwm_right = SpeedPID_Calc(&pid_right);
//        //Motor_Set_Right(pwm_right);
//    }
}


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if( huart == &huart3)//判断中断源
    {
        if(g_ucUsart3ReceiveData == 'A')    {task_start(TASK_1);}
        if(g_ucUsart3ReceiveData == 'B')    {task_start(TASK_2);}
				if(g_ucUsart3ReceiveData == 'C')    {task_start(TASK_3);}
        if(g_ucUsart3ReceiveData =='D' )    {task_start(TASK_4);}
            
        HAL_UART_Receive_IT( &huart3, &g_ucUsart3ReceiveData, 1);//继续进行中断接收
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
