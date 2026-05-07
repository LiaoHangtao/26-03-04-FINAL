#ifndef __TRACKING_H
#define __TRACKING_H


#include "main.h"
#include "bluetooth.h"
#include <stdio.h>
#include <math.h>
#include "motor.h"
#include "pid.h"


/*引脚宏定义*/
#define		ADC_HANDLE		hadc1

/*stm32引脚使用情况
*ADC用的更多的其实是直接在cubeMX里面配置好就行
*Analog模式
*
*	ADC1			|		ADC2
*					|		
*	in0		PA0		|		in0		PA0
*	in1		PA1		|		in1		PA1
*	in2		PA2		|		in2		PA2
*	in3		PA3		|		in3		PA3
*	in4		PA4		|		in4		PA4
*	in5		PA5		|		in5		PA5
*	in6		PA6		|		in6		PA6
*	in7		PA7		|		in7		PA7
*					|                
*	in8		PB0		|		in8		PB0
*	in9		PB1		|		in9		PB1
*					|
*/


#define CALI_TIMES 50 //采样50次取平均作为白底基准adc值
#define TRACK_THRESHOLD  3300 // 黑白分界线（按你实际值微调）

//电机参数配置：
//#define 	MOTOR_BASIC_SPEED		300
#define		K_p						150.0f
#define 	K_i						0.05f



// ====================== 1. 行驶状态枚举 ======================
//typedef enum {
//    MODE_IDLE = 0,		// 待机
//	MODE_STOP,
//    MODE_GO_STRAIGHT,   // 直线定距
//    MODE_TRACKING,      // 循线（含圆弧）
//    MODE_TURN_90_LEFT,
//    MODE_TURN_90_RIGHT,
//    MODE_TURN_ASSIGN    // 任意角度转向
//} RunMode_TypeDef;






// ====================== 2. 全局参数 ======================
//float target_dist = 50.0f;    // 目标距离 cm
//float target_angle = 30.0f;   // 目标转角 deg
//float base_speed = 150;       // 基础速度 PWM


//adc数据处理数组：
extern uint16_t adc_buf[8];
extern uint16_t recv[8];
extern uint16_t smooth[8];
extern uint16_t bin[8];
extern uint16_t gray[8];

extern uint16_t qwq[8];

//全局变量，八路循迹读取完成一帧，与主函数共用：
extern int adc_cpltSign;





extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;




//白底校准：
uint16_t* Track_Calibrate_White(uint16_t *);

//接收原始ADC数据：
void Tracking_ReceiveADCData();

//滤波：
void ADC_filter(uint16_t* , uint16_t* );
	
//二值化：
void ADC_Binary(uint16_t* , uint16_t * );

//获取相对灰度：
uint16_t* ADC_getGray(uint16_t* ,uint16_t* );

//获取黑线平均中心偏移值：
float Tracking_getCenterPos_bin(uint16_t* );

//完整循迹任务代码：
void Tracking_Task();

uint16_t ADC_getThreshold(uint16_t* );

//传感器数据更新：
void Track_Sensor_Update(void);

//范围一字节循迹状态码
uint8_t Tracking_getStateCode (uint16_t* data);


#endif

