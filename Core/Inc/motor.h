#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"


//（暂时没用到）物理量测量数据定义：
//单位：mm
#define		TIRE_DIAMETER		48		/*轮子直径*/
#define		TIRE_DISTANCE		138		/*两轮子间距*/


//CubeMX参数——计数周期（自动重装载周期-1）：
#define		PWM_COUNTER_PERIOD	999



///*==================硬件引脚定义（版本1）==================*/
////STBY
//#define		TB6612_STBY_PORT		GPIOB
//#define		TB6612_STBY_PIN		GPIO_PIN_1

////右电机		A电机		紫色线						
//#define		RIGHT_IN1_PORT		GPIOB			
//#define		RIGHT_IN1_PIN		GPIO_PIN_12      /*ain1 = PB12*/
//#define		RIGHT_IN2_PORT		GPIOB            
//#define		RIGHT_IN2_PIN		GPIO_PIN_13      /*ain2 = PB13*/
//#define		RIGHT_PWM_HANDLE		htim2            
//#define		RIGHT_PWM_CHANNEL	TIM_CHANNEL_1 	/*tim2_channel1 = PA0,PA15*/

////左电机（车头朝前）B电机		棕色线
//#define		LEFT_IN1_PORT		GPIOB
//#define		LEFT_IN1_PIN			GPIO_PIN_14		/*bin1 = PB14*/
//#define		LEFT_IN2_PORT		GPIOB
//#define		LEFT_IN2_PIN			GPIO_PIN_15		/*bin2 = PB15*/
//#define		LEFT_PWM_HANDLE		htim2
//#define		LEFT_PWM_CHANNEL		TIM_CHANNEL_2 	/*tim2_channel2 = PA1,PB3*/



/*==================硬件引脚定义（版本2）==================*/
//STBY
#define		TB6612_STBY_PORT		GPIOB
#define		TB6612_STBY_PIN		GPIO_PIN_1		/*STBY = PB1*/

//右电机		A电机		紫色线						
#define		RIGHT_IN1_PORT		GPIOA			
#define		RIGHT_IN1_PIN		GPIO_PIN_10      /*ain1 = PA10*/
#define		RIGHT_IN2_PORT		GPIOA            
#define		RIGHT_IN2_PIN		GPIO_PIN_9      /*ain2 = PA9*/
#define		RIGHT_PWM_HANDLE		htim4            
#define		RIGHT_PWM_CHANNEL	TIM_CHANNEL_3 	/*PWMA,tim4_channel3*/

//左电机（车头朝前）B电机		棕色线
#define		LEFT_IN1_PORT		GPIOA
#define		LEFT_IN1_PIN			GPIO_PIN_11		/*bin1 = PA11*/
#define		LEFT_IN2_PORT		GPIOA
#define		LEFT_IN2_PIN			GPIO_PIN_12		/*bin2 = PA12*/
#define		LEFT_PWM_HANDLE		htim4
#define		LEFT_PWM_CHANNEL		TIM_CHANNEL_4 	/*PWMB,tim4_channel4*/


//编码器：左电机(E2)，右电机(E1)句柄宏定义
#define		LEFT_ENCODER_TIM_PORT		htim2
#define		RIGHT_ENCODER_TIM_PORT		htim3

//声明外部句柄：定时器句柄
extern TIM_HandleTypeDef htim1; //10ms定时器
extern TIM_HandleTypeDef htim2; //编码器
extern TIM_HandleTypeDef htim3; //编码器
extern TIM_HandleTypeDef htim4; //电机PWM输出


/*===============================================================*/

//电机基础转速配置：（100%转速，PWM=1000）
#define 	MOTOR_BASIC_SPEED		200

//原本打算在这里写一个PID参数的宏定义，后来放弃了
#define		Kp_track				50


//编码器转速计算公式-参数宏定义
#define 	SAMPLING_PERIOD		50		/*采样周期10ms*/
#define		ENCODER_PPR			13		/*电机每转脉冲数ppr=13*/
#define		REDUCTION_RATIO		20		/*电机减速比i=20*/


/*===================函数原型声明===================*/
void Motor_Init(void); //电机初始化

/*以下为电机设置速度-旧函数*/
void Motor_turnLeft(void);
void Motor_turnRight(void);

void Motor_forward(void);
void Motor_backward(void);

/*以下为电机设置速度-新函数*/
void Motor_Set_Left(int16_t speed);
void Motor_Set_Right(int16_t speed);

void Motor_Line(int16_t speed);
void Motor_Set(int16_t left_speed,int16_t right_speed);
void Motor_Brake(void);

/**/
void Encoder_Init(void);
float rpm_filter(float new_rpm);
float Motor_getRPM_left(void);
float Motor_getRPM_right(void);


float Motor_getDistance();

void Encoder_getCounter();

#endif

