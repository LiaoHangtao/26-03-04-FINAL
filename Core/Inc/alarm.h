#ifndef __ALARM_H
#define __ALARM_H


//引脚宏定义：
//LED1：
#define		ALARM_LED1_PORT			GPIOC
#define		ALARM_LED1_PIN			GPIO_PIN_13
//LED接PB10，开漏输出，悬空

//LED2:
#define		ALARM_LED2_PORT			GPIOC
#define		ALARM_LED2_PIN			GPIO_PIN_14

//LED3:
#define		ALARM_LED3_PORT			GPIOB
#define		ALARM_LED3_PIN			GPIO_PIN_0

//LED4:
#define		ALARM_LED4_PORT			GPIOB
#define		ALARM_LED4_PIN			GPIO_PIN_2

//蜂鸣器：
#define		ALARM_BUZZER_PORT		GPIOC
#define		ALARM_BUZZER_PIN		GPIO_PIN_15
//有源蜂鸣器，低电平触发



void Alarm_Buzzer_LED_Task(void);
void Alarm_Buzzer_LED_Trigger(int LED);

#endif
